//! Contact d'un solide déformable avec des obstacles rigides **fixes**.
//!
//! Chaque sommet est un point matériel de masse concentrée. S'il pénètre un
//! obstacle, il est ramené à sa surface (projection de position) et sa vitesse
//! est corrigée : restitution de Newton sur la composante normale, frottement de
//! Coulomb sur la composante tangente. Le contact est donc **passif** : il ne
//! crée pas d'énergie. Les obstacles ne bougent pas : pas de réaction sur un
//! corps rigide mobile (voir la fiche).

use std::collections::HashMap;

use engine_core::Primitive;
use glam::{DMat3, DQuat, DVec3};

use crate::DeformableError;
use crate::friction::Frictional;
use crate::mesh::TetMesh;
use crate::rigid::RigidBody;
use crate::solve::{Scheme, Solid, State};

/// Largeur du lissage de la pénalité, en fraction de la taille moyenne des faces.
/// Au-dessous de cette pénétration `ε`, la force est `κ d² / (2 ε)` au lieu de `κ d`
/// (puis `κ (d − ε/2)` au-delà) : sa dérivée est continue. Avec le seuil brut `κ d₊`,
/// la raideur saute de `0` à `κ` quand un point entre en contact, et un appui plat
/// (des centaines de points à la même pénétration) faisait cycler Newton entre « tous
/// en contact » et « aucun ». Pénétration moyenne ajoutée au repos : `ε / 2`.
const PENALTY_SMOOTHING: f64 = 1e-4;

/// Raideur de pénalité des faces par défaut : `FACE_STIFFNESS_FACTOR · E / h`
/// (N/m³). Point de départ (10 à 100 selon l'assistant de recherche, sans source)
/// à calibrer : voir la fiche.
const FACE_STIFFNESS_FACTOR: f64 = 10.0;

/// Tours d'ensemble actif au plus par pas.
const CONTACT_ROUNDS: usize = 12;

/// Point d'échantillonnage d'une face de bord : barycentres sur ses trois sommets
/// et part de la surface de la face (règle de Gauss à trois points, ordre 2).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Sample {
    pub(crate) nodes: [usize; 3],
    pub(crate) weights: [f64; 3],
    /// Surface représentée (m²), au repos.
    pub(crate) area: f64,
}

/// Écart d'un point d'échantillonnage à une surface, linéarisé au début du pas :
/// `g(p) = offset + normal · p` (plan tangent à la surface de fin de pas, au point
/// le plus proche du point de départ). Normale gelée pendant le pas, comme celle
/// des sommets tenus : la pénalité est alors linéaire par morceaux et la rigidité
/// de Newton exacte.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Gap {
    /// Point d'échantillonnage de la face (la règle de base, ou un point d'une face
    /// raffinée près d'un petit objet : voir [`Solid::face_gaps`]).
    pub(crate) sample: Sample,
    pub(crate) surface: usize,
    pub(crate) normal: DVec3,
    pub(crate) offset: f64,
    /// Raideur totale (N/m) au-delà de laquelle la surface ne peut pas être tenue
    /// par pénalité : voir [`BODY_STIFFNESS_LIMIT`].
    pub(crate) cap: f64,
    /// Groupe qui partage ce plafond : le corps (toutes ses formes), `0` pour un
    /// obstacle fixe.
    pub(crate) group: usize,
}

/// Point d'échantillonnage en pénétration d'une surface.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PenaltyContact {
    /// Indice du point dans la liste des écarts.
    pub(crate) index: usize,
    pub(crate) group: usize,
    pub(crate) sample: Sample,
    /// Surface touchée (indice dans la liste des surfaces).
    pub(crate) surface: usize,
    /// Normale sortante de la surface.
    pub(crate) normal: DVec3,
    /// Raideur tangente du point (N/m) : `κ · surface représentée`, fois `min(d/ε, 1)`.
    pub(crate) stiffness: f64,
    /// Force normale (N), qui croît avec la pénétration `d` : `κ S ψ(d)`.
    pub(crate) force: f64,
}

/// Faces de bord d'un maillage (celles qui n'appartiennent qu'à un tétraèdre),
/// trois points de Gauss par face, et la raideur de pénalité par défaut `FACE_STIFFNESS_FACTOR · E / h`
/// (`h = √(2 S)`, `S` : surface moyenne d'une face).
pub(crate) fn face_samples(mesh: &TetMesh, young: f64) -> (Vec<Sample>, f64) {
    let mut faces: HashMap<[usize; 3], usize> = HashMap::new();
    for tet in mesh.tets() {
        for skip in 0..4 {
            let mut face: Vec<usize> = (0..4).filter(|k| *k != skip).map(|k| tet[k]).collect();
            face.sort_unstable();
            *faces.entry([face[0], face[1], face[2]]).or_insert(0) += 1;
        }
    }
    let mut boundary: Vec<[usize; 3]> = faces
        .into_iter()
        .filter_map(|(face, count)| (count == 1).then_some(face))
        .collect();
    boundary.sort_unstable();
    let rest = mesh.rest();
    let corner = [
        [2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0],
        [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0],
        [1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0],
    ];
    let mut samples = Vec::with_capacity(3 * boundary.len());
    let mut total = 0.0;
    for face in &boundary {
        let area = 0.5
            * (rest[face[1]] - rest[face[0]])
                .cross(rest[face[2]] - rest[face[0]])
                .length();
        total += area;
        for weights in corner {
            samples.push(Sample {
                nodes: *face,
                weights,
                area: area / 3.0,
            });
        }
    }
    let stiffness = if boundary.is_empty() || total <= 0.0 {
        0.0
    } else {
        FACE_STIFFNESS_FACTOR * young / (2.0 * total / boundary.len() as f64).sqrt()
    };
    (samples, stiffness)
}

/// Largeur du lissage de la pénalité pour ces points : `PENALTY_SMOOTHING` fois la
/// taille moyenne des faces (`√(2 S)`, `S` : surface moyenne).
pub(crate) fn face_smoothing(samples: &[Sample]) -> f64 {
    let faces = samples.len() / 3;
    if faces == 0 {
        return 0.0;
    }
    let mean = samples.iter().map(|s| s.area).sum::<f64>() / faces as f64;
    PENALTY_SMOOTHING * (2.0 * mean).sqrt()
}

/// Obstacle rigide fixe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Obstacle {
    /// Demi-espace `(x − point) · normal ≤ 0` (le solide est du côté `normal`).
    Plane {
        /// Un point du plan (m).
        point: DVec3,
        /// Normale unitaire, vers l'extérieur de l'obstacle.
        normal: DVec3,
    },
    /// Boule pleine.
    Sphere {
        /// Centre (m).
        center: DVec3,
        /// Rayon (m, `> 0`).
        radius: f64,
    },
    /// Capsule pleine d'axe `z` du repère de la capsule : segment `[−l, l]` élargi
    /// du rayon `r`.
    Capsule {
        /// Centre (m).
        center: DVec3,
        /// Demi-longueur du segment, hors calottes (m, `> 0`).
        half_length: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
        /// Orientation de la capsule.
        orientation: DQuat,
    },
    /// Cylindre plein d'axe `z` du repère du cylindre.
    Cylinder {
        /// Centre (m).
        center: DVec3,
        /// Demi-hauteur (m, `> 0`).
        half_height: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
        /// Orientation du cylindre.
        orientation: DQuat,
    },
    /// Boîte pleine, orientée.
    Box {
        /// Centre (m).
        center: DVec3,
        /// Demi-arêtes (m, `> 0`) dans le repère de la boîte.
        half: DVec3,
        /// Orientation de la boîte.
        orientation: DQuat,
    },
}

fn pack(v: DVec3, w: DVec3) -> [f64; 6] {
    [v.x, v.y, v.z, w.x, w.y, w.z]
}

fn unpack(g: &[f64; 6]) -> (DVec3, DVec3) {
    (DVec3::new(g[0], g[1], g[2]), DVec3::new(g[3], g[4], g[5]))
}

impl Obstacle {
    /// Plan défini par un point et une normale (normalisée ici).
    pub fn plane(point: DVec3, normal: DVec3) -> Result<Self, DeformableError> {
        if !(point.is_finite() && normal.is_finite() && normal.length() > 0.0) {
            return Err(DeformableError::InvalidInput(
                "plan : point et normale finis, normale non nulle",
            ));
        }
        Ok(Self::Plane {
            point,
            normal: normal.normalize(),
        })
    }

    /// Taille de l'empreinte que l'obstacle laisse sur une face : rayon d'une boule,
    /// d'une capsule ou d'un cylindre, dimension intermédiaire d'un pavé (posé à plat
    /// sur sa plus grande face, son empreinte a pour côté la plus petite des deux
    /// grandes dimensions). `∞` pour un plan : pas de raffinement des faces.
    pub fn contact_scale(&self) -> f64 {
        match *self {
            Self::Plane { .. } => f64::INFINITY,
            Self::Sphere { radius, .. }
            | Self::Capsule { radius, .. }
            | Self::Cylinder { radius, .. } => radius,
            Self::Box { half, .. } => {
                let mut sorted = half.to_array();
                sorted.sort_by(f64::total_cmp);
                sorted[1]
            }
        }
    }

    /// Boule qui contient l'obstacle (centre, rayon) ; `None` pour un plan, qui
    /// n'est pas borné.
    fn bounding_sphere(&self) -> Option<(DVec3, f64)> {
        match *self {
            Self::Plane { .. } => None,
            Self::Sphere { center, radius } => Some((center, radius)),
            Self::Capsule {
                center,
                half_length,
                radius,
                ..
            } => Some((center, half_length + radius)),
            Self::Cylinder {
                center,
                half_height,
                radius,
                ..
            } => Some((center, half_height.hypot(radius))),
            Self::Box { center, half, .. } => Some((center, half.length())),
        }
    }

    /// Distance signée de `p` à la surface (négative à l'intérieur) et normale
    /// sortante au point le plus proche (ou, à l'intérieur, de la face la plus
    /// proche).
    pub fn signed_distance(&self, p: DVec3) -> (f64, DVec3) {
        match *self {
            Self::Plane { point, normal } => ((p - point).dot(normal), normal),
            Self::Sphere { center, radius } => {
                Primitive::Sphere { radius }.signed_distance(p - center)
            }
            Self::Capsule {
                center,
                half_length,
                radius,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let (d, normal) = Primitive::Capsule {
                    half_length,
                    radius,
                }
                .signed_distance(local);
                (d, orientation * normal)
            }
            Self::Cylinder {
                center,
                half_height,
                radius,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let (d, normal) = Primitive::Cylinder {
                    half_height,
                    radius,
                }
                .signed_distance(local);
                (d, orientation * normal)
            }
            Self::Box {
                center,
                half,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let (d, normal) = Primitive::Box { half }.signed_distance(local);
                (d, orientation * normal)
            }
        }
    }
}

/// Surface de contact d'un pas : sa pose au début et à la fin du pas.
struct Surface {
    start: Obstacle,
    end: Obstacle,
    /// Indice du corps rigide qui la porte (`None` : obstacle fixe).
    body: Option<usize>,
}

/// Mouvement d'un corps rigide supposé pendant un pas.
#[derive(Clone, Copy)]
struct Motion {
    velocity: DVec3,
    angular: DVec3,
    /// Centre au début du pas (pour la vitesse d'un point de la surface).
    start: DVec3,
    /// Masse du corps (kg).
    mass: f64,
    /// Inverse de son inertie dans le monde (kg⁻¹ m⁻²).
    inverse_inertia: DMat3,
    /// Vitesses (linéaire, angulaire) qu'il aurait en fin de pas sans contact.
    free: (DVec3, DVec3),
}

impl Motion {
    /// Centre du corps à la fin du pas (bras de levier des impulsions).
    fn end(&self, time_step: f64) -> DVec3 {
        self.start + self.velocity * time_step
    }

    fn at(&self, p: DVec3) -> DVec3 {
        self.velocity + self.angular.cross(p - self.start)
    }

    /// Ce qu'une impulsion et un moment changent à la vitesse du point `p` de la surface.
    fn change(&self, (impulse, moment): (DVec3, DVec3), p: DVec3) -> DVec3 {
        impulse / self.mass + (self.inverse_inertia * moment).cross(p - self.start)
    }
}

/// Sommet tenu sur une surface pendant le pas.
#[derive(Clone, Copy)]
struct Held {
    normal: DVec3,
    /// Déplacement imposé selon `normal` (m).
    shift: f64,
    surface: usize,
}

/// Résultat d'un passage : état suivant, sommets en contact, impulsion et
/// moment angulaire reçus par chaque corps rigide (autour de son centre).
struct Pass {
    next: State,
    touching: usize,
    impulses: Vec<(DVec3, DVec3)>,
    /// Dérivée des impulsions des corps (6 composantes chacun : linéaire puis
    /// angulaire) par rapport à leurs vitesses supposées, en ligne :
    /// `jacobian[6 B × ligne + colonne]`. Poussée normale des sommets tenus
    /// seulement (ni frottement ni pénalité des faces) ; `None` sans
    /// factorisation directe.
    jacobian: Option<Vec<f64>>,
    /// Chaleur du frottement de chaque sommet (J) sur ce passage.
    friction_heat: Vec<f64>,
}

/// Passes du point fixe qui repartent de la solution de la passe précédente.
const WARM_PASSES: usize = 12;

/// Résultat d'un pas avec corps rigides.
#[derive(Debug, Clone, PartialEq)]
pub struct StepReport {
    /// Sommets en contact à la fin du pas.
    pub touching: usize,
    /// Sous-pas faits : `1` si le pas est passé tel quel, plus s'il a fallu le subdiviser.
    pub substeps: usize,
    /// Chaleur du frottement de chaque sommet (J) pendant le pas : énergie cinétique relative
    /// à la surface retirée par le frottement de Coulomb des sommets tenus et des faces
    /// (`½ m δ (2 v_t − δ)` pour une vitesse tangente `v_t` réduite de `δ`). Elle est donnée
    /// **entièrement au solide** (le partage avec l'autre corps dépend de ses propriétés
    /// thermiques, que le moteur n'a pas) ; la correction finale de position
    /// ([`Solid::collide`]) n'est pas comptée. À diviser par le pas pour la donner à
    /// [`Solid::heat_step`] en W.
    pub friction_heat: Vec<f64>,
}

/// Niveaux de subdivision d'un pas qui échoue (`2^4 = 16` sous-pas au plus).
const MAX_SPLITS: usize = 4;

/// Itérations au plus du couplage avec les corps rigides.
const BODY_ITERATIONS: usize = 80;

/// Profondeur de l'accélération d'Anderson (nombre d'itérations passées gardées) et
/// pas de la première itération.
const ANDERSON_DEPTH: usize = 8;
const ANDERSON_BETA: f64 = 0.5;

/// Itération suivante d'un point fixe `x ← x + r(x)` par accélération d'Anderson
/// (D. G. Anderson, *J. ACM* 12(4), 1965, pp. 547–560, DOI 10.1145/321296.321305 ;
/// H. F. Walker et P. Ni, *SIAM J. Numer. Anal.* 49(4), 2011, pp. 1715–1735,
/// DOI 10.1137/10078356X : références bibliographiques vérifiées) : `x⁺ = x + β r − Σ γⱼ (Δxⱼ + β Δrⱼ)`, `γ`
/// minimisant `‖r − Σ γⱼ Δrⱼ‖` (équations normales, régularisées). `history`
/// garde les `(x, r)` passés.
fn anderson(history: &mut Vec<(Vec<f64>, Vec<f64>)>, x: &[f64], r: &[f64]) -> Vec<f64> {
    history.push((x.to_vec(), r.to_vec()));
    if history.len() > ANDERSON_DEPTH + 1 {
        history.remove(0);
    }
    let m = history.len() - 1;
    let mut next: Vec<f64> = x
        .iter()
        .zip(r)
        .map(|(x, r)| x + ANDERSON_BETA * r)
        .collect();
    if m == 0 {
        return next;
    }
    let dx: Vec<Vec<f64>> = (0..m)
        .map(|j| {
            history[j + 1]
                .0
                .iter()
                .zip(&history[j].0)
                .map(|(a, b)| a - b)
                .collect()
        })
        .collect();
    let dr: Vec<Vec<f64>> = (0..m)
        .map(|j| {
            history[j + 1]
                .1
                .iter()
                .zip(&history[j].1)
                .map(|(a, b)| a - b)
                .collect()
        })
        .collect();
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    // Équations normales `(ΔRᵀ ΔR + λ I) γ = ΔRᵀ r`.
    let mut matrix = vec![vec![0.0; m + 1]; m];
    for i in 0..m {
        for j in 0..m {
            matrix[i][j] = dot(&dr[i], &dr[j]);
        }
        matrix[i][m] = dot(&dr[i], r);
    }
    let largest = (0..m).map(|i| matrix[i][i]).fold(0.0, f64::max);
    if largest <= 0.0 {
        return next;
    }
    for (i, row) in matrix.iter_mut().enumerate() {
        row[i] += 1e-10 * largest;
    }
    // Élimination de Gauss avec pivot partiel.
    for col in 0..m {
        let pivot = (col..m)
            .max_by(|a, b| matrix[*a][col].abs().total_cmp(&matrix[*b][col].abs()))
            .unwrap_or(col);
        matrix.swap(col, pivot);
        let d = matrix[col][col];
        if d.abs() <= 0.0 {
            return next;
        }
        for row in col + 1..m {
            let factor = matrix[row][col] / d;
            for k in col..=m {
                let sub = matrix[col][k] * factor;
                matrix[row][k] -= sub;
            }
        }
    }
    let mut gamma = vec![0.0; m];
    for i in (0..m).rev() {
        let tail: f64 = (i + 1..m).map(|j| matrix[i][j] * gamma[j]).sum();
        gamma[i] = (matrix[i][m] - tail) / matrix[i][i];
    }
    if !gamma.iter().all(|g| g.is_finite()) {
        return next;
    }
    for (j, g) in gamma.iter().enumerate() {
        for (n, (dx, dr)) in next.iter_mut().zip(dx[j].iter().zip(&dr[j])) {
            *n -= g * (dx + ANDERSON_BETA * dr);
        }
    }
    next
}

/// Dérivée du résidu `r(x) = G(x) − x` du couplage avec les corps rigides,
/// `M⁻¹ ∂J/∂x − I` (en ligne), `M⁻¹` agissant par corps (masse, inertie à
/// l'orientation de départ).
fn coupling_matrix(bodies: &[RigidBody], jacobian: &[f64]) -> Vec<f64> {
    let size = 6 * bodies.len();
    let mut matrix = vec![0.0; size * size];
    for (k, b) in bodies.iter().enumerate() {
        let inverse = b.inverse_inertia_at(b.orientation);
        for column in 0..size {
            let entry = |row: usize| jacobian[row * size + column];
            let linear = DVec3::new(entry(6 * k), entry(6 * k + 1), entry(6 * k + 2)) / b.mass;
            let angular =
                inverse * DVec3::new(entry(6 * k + 3), entry(6 * k + 4), entry(6 * k + 5));
            for axis in 0..3 {
                matrix[(6 * k + axis) * size + column] = linear[axis];
                matrix[(6 * k + 3 + axis) * size + column] = angular[axis];
            }
        }
    }
    for i in 0..size {
        matrix[i * size + i] -= 1.0;
    }
    matrix
}

/// Résout `B y = r` (`B` dense, en ligne), par élimination de Gauss avec
/// pivot partiel ; `None` si `B` est singulière.
fn solve_dense(size: usize, b: &[f64], r: &[f64]) -> Option<Vec<f64>> {
    let mut matrix: Vec<Vec<f64>> = (0..size)
        .map(|i| {
            let mut row = b[i * size..(i + 1) * size].to_vec();
            row.push(r[i]);
            row
        })
        .collect();
    for col in 0..size {
        let pivot = (col..size)
            .max_by(|a, b| matrix[*a][col].abs().total_cmp(&matrix[*b][col].abs()))
            .unwrap_or(col);
        matrix.swap(col, pivot);
        let d = matrix[col][col];
        if d.abs() <= 1e-300 || !d.is_finite() {
            return None;
        }
        for row in col + 1..size {
            let factor = matrix[row][col] / d;
            for k in col..=size {
                let sub = matrix[col][k] * factor;
                matrix[row][k] -= sub;
            }
        }
    }
    let mut y = vec![0.0; size];
    for i in (0..size).rev() {
        let tail: f64 = (i + 1..size).map(|j| matrix[i][j] * y[j]).sum();
        y[i] = (matrix[i][size] - tail) / matrix[i][i];
    }
    y.iter().all(|v| v.is_finite()).then_some(y)
}

/// Plafond de la raideur de contact d'un corps, en `m / h²` : au-delà, un pas de
/// temps contient moins d'une demi-période du ressort que forment le corps et la
/// surface.
const BODY_STIFFNESS_LIMIT: f64 = 0.25;

fn gaps_cap(gaps: &[Option<Gap>], sample: usize) -> f64 {
    gaps[sample].map_or(f64::INFINITY, |g| g.cap)
}

/// Points de Gauss d'un triangle (ordre 2), en barycentriques.
const GAUSS: [[f64; 3]; 3] = [
    [2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0],
    [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0],
    [1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0],
];

/// Profondeur maximale de la subdivision d'une face près d'un petit objet : le côté
/// d'un sous-triangle descend à `côté de la face / 2^MAX_REFINEMENT`.
const MAX_REFINEMENT: u32 = 9;

/// Sous-triangles d'une face de sommets `corners`, rendus avec leur profondeur (la
/// surface d'un sous-triangle est celle de la face divisée par `4^profondeur`).
/// Subdivision en quadtree : un triangle est coupé en quatre (milieux des côtés) tant
/// que sa plus grande arête dépasse la taille de l'empreinte d'un obstacle proche
/// ([`Obstacle::contact_scale`]), « proche » voulant dire à moins d'une arête de son
/// centre. Seul le voisinage de l'obstacle est raffiné : un objet bien plus petit que
/// les mailles ne passe plus entre les points de Gauss, pour un coût en `O(profondeur)`
/// triangles par face et pas en `4^profondeur`.
#[cfg(test)]
fn refine_face(corners: [DVec3; 3], surfaces: &[Obstacle]) -> Vec<([[f64; 3]; 3], u32)> {
    refine_face_near(corners, surfaces, (0..surfaces.len()).collect())
        .into_iter()
        .map(|leaf| (leaf.triangle, leaf.depth))
        .collect()
}

/// Plus grande arête d'un triangle.
fn longest_edge(p: [DVec3; 3]) -> f64 {
    (p[1] - p[0])
        .length()
        .max((p[2] - p[1]).length())
        .max((p[0] - p[2]).length())
}

/// Parmi les obstacles `candidates`, ceux qui peuvent être à moins de `edge` d'un
/// point du triangle `p` (boule englobante contre boîte du triangle). Les autres en
/// sont plus loin : ils ne peuvent ni le faire subdiviser, ni être le plus proche
/// d'un de ses points à moins de `edge`. Un plan est toujours gardé.
fn near_triangle(
    surfaces: &[Obstacle],
    candidates: &[usize],
    p: [DVec3; 3],
    edge: f64,
) -> Vec<usize> {
    let (low, high) = (p[0].min(p[1]).min(p[2]), p[0].max(p[1]).max(p[2]));
    // Marge relative : un arrondi ne doit pas écarter un obstacle à la limite.
    let reach = edge * (1.0 + 1e-9) + 1e-12;
    candidates
        .iter()
        .copied()
        .filter(|&k| {
            surfaces[k]
                .bounding_sphere()
                .is_none_or(|(center, radius)| {
                    (center.clamp(low, high) - center).length() <= radius + reach
                })
        })
        .collect()
}

/// Sous-triangle retenu par [`refine_face_near`].
struct Leaf {
    triangle: [[f64; 3]; 3],
    depth: u32,
    /// Obstacles à moins de `edge` du sous-triangle (indices dans `surfaces`).
    near: Vec<usize>,
    edge: f64,
}

/// Comme [`refine_face`] (mêmes feuilles, même ordre), en ne gardant à chaque
/// niveau que les obstacles proches du sous-triangle : le coût ne croît plus avec
/// le nombre d'obstacles éloignés.
fn refine_face_near(corners: [DVec3; 3], surfaces: &[Obstacle], near: Vec<usize>) -> Vec<Leaf> {
    let bary = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut leaves = Vec::new();
    let mut stack = vec![(bary, 0u32, near)];
    while let Some((triangle, depth, candidates)) = stack.pop() {
        let point = |b: [f64; 3]| corners[0] * b[0] + corners[1] * b[1] + corners[2] * b[2];
        let p = triangle.map(point);
        let edge = longest_edge(p);
        let near = near_triangle(surfaces, &candidates, p, edge);
        let centre = (p[0] + p[1] + p[2]) / 3.0;
        let split = depth < MAX_REFINEMENT
            && near.iter().any(|&k| {
                let s = &surfaces[k];
                let size = s.contact_scale();
                size.is_finite() && size > 0.0 && edge > size && s.signed_distance(centre).0 < edge
            });
        if !split {
            leaves.push(Leaf {
                triangle,
                depth,
                near,
                edge,
            });
            continue;
        }
        let mid = |i: usize, j: usize| -> [f64; 3] {
            std::array::from_fn(|k| 0.5 * (triangle[i][k] + triangle[j][k]))
        };
        let (ab, bc, ca) = (mid(0, 1), mid(1, 2), mid(2, 0));
        // Empilé à l'envers pour garder un ordre de sortie fixe (a, b, c, milieu).
        stack.push(([ab, bc, ca], depth + 1, near.clone()));
        stack.push(([ca, bc, triangle[2]], depth + 1, near.clone()));
        stack.push(([ab, triangle[1], bc], depth + 1, near.clone()));
        stack.push(([triangle[0], ab, ca], depth + 1, near));
    }
    leaves
}

impl Solid {
    /// Écart linéarisé de chaque point d'échantillonnage à la surface la plus
    /// proche, pour les positions de départ `x` (voir [`Gap`]).
    pub(crate) fn face_gaps(
        &self,
        x: &[DVec3],
        surfaces: &[Obstacle],
        caps: &[(usize, f64)],
    ) -> Vec<Option<Gap>> {
        let mut gaps = Vec::with_capacity(self.samples.len());
        for face in self.samples.as_chunks::<3>().0 {
            let nodes = face[0].nodes;
            let corners = nodes.map(|node| x[node]);
            let face_area = face.iter().map(|s| s.area).sum::<f64>();
            // Obstacles à moins d'une arête de la face, puis de chaque sous-triangle :
            // mêmes résultats qu'en parcourant tous les obstacles à chaque point, sans
            // ce coût (quadratique en nombre d'obstacles, mesuré).
            let edge = longest_edge(corners);
            let all: Vec<usize> = (0..surfaces.len()).collect();
            let near = near_triangle(surfaces, &all, corners, edge);
            let closest = |indices: &[usize], point: DVec3| {
                indices
                    .iter()
                    .map(|&k| (k, surfaces[k].signed_distance(point)))
                    .min_by(|a, b| a.1.0.total_cmp(&b.1.0))
            };
            for leaf in refine_face_near(corners, surfaces, near.clone()) {
                let (triangle, depth) = (leaf.triangle, leaf.depth);
                let area = face_area / 4f64.powi(depth as i32);
                for gauss in GAUSS {
                    // Poids barycentriques du point, dans la face entière.
                    let weights: [f64; 3] = std::array::from_fn(|k| {
                        triangle
                            .iter()
                            .zip(gauss)
                            .map(|(corner, g)| corner[k] * g)
                            .sum()
                    });
                    let sample = Sample {
                        nodes,
                        weights,
                        area: area / 3.0,
                    };
                    let point: DVec3 = nodes
                        .iter()
                        .zip(&weights)
                        .map(|(node, w)| x[*node] * *w)
                        .sum();
                    // Le plus proche des voisins du sous-triangle s'il est à moins
                    // d'une de ses arêtes (aucun autre ne peut l'être), sinon de
                    // ceux de la face, sinon de tous les obstacles.
                    let best = match closest(&leaf.near, point) {
                        Some(best) if best.1.0 < leaf.edge => Some(best),
                        _ => match closest(&near, point) {
                            Some(best) if best.1.0 < edge => Some(best),
                            _ => closest(&all, point),
                        },
                    };
                    gaps.push(best.map(|(surface, (distance, normal))| Gap {
                        sample,
                        surface,
                        normal,
                        offset: distance - normal.dot(point),
                        group: caps[surface].0,
                        cap: caps[surface].1,
                    }));
                }
            }
        }
        gaps
    }

    /// Points d'échantillonnage en pénétration, pour les positions `x`.
    pub(crate) fn penalty_contacts(
        &self,
        x: &[DVec3],
        gaps: &[Option<Gap>],
    ) -> Vec<PenaltyContact> {
        let mut touching = Vec::new();
        for (index, gap) in gaps.iter().enumerate() {
            let Some(gap) = gap else { continue };
            let sample = gap.sample;
            let point: DVec3 = sample
                .nodes
                .iter()
                .zip(&sample.weights)
                .map(|(node, w)| x[*node] * *w)
                .sum();
            let distance = gap.offset + gap.normal.dot(point);
            if distance < 0.0 {
                let depth = -distance;
                let full = self.face_stiffness * sample.area;
                let smoothing = self.face_smoothing;
                // `ψ(d) = d² / (2ε)` pour `d < ε`, `d − ε/2` au-delà ; `ψ' = min(d/ε, 1)`.
                let (value, slope) = if depth < smoothing {
                    (depth * depth / (2.0 * smoothing), depth / smoothing)
                } else {
                    (depth - 0.5 * smoothing, 1.0)
                };
                touching.push(PenaltyContact {
                    index,
                    group: gap.group,
                    sample,
                    surface: gap.surface,
                    normal: gap.normal,
                    stiffness: full * slope,
                    force: full * value,
                });
            }
        }
        // Un corps léger ne tient pas sur un ressort plus raide que `m / h²` : le
        // point fixe sur ses vitesses diverge. La raideur totale d'une surface est
        // donc plafonnée (le corps s'enfonce un peu plus, de `g h²` au repos).
        let mut total: Vec<f64> = Vec::new();
        for c in &touching {
            if total.len() <= c.group {
                total.resize(c.group + 1, 0.0);
            }
            total[c.group] += c.stiffness;
        }
        for c in &mut touching {
            let cap = gaps_cap(gaps, c.index);
            if total[c.group] > cap {
                let factor = cap / total[c.group];
                c.stiffness *= factor;
                c.force *= factor;
            }
        }
        touching
    }

    /// Avance l'état d'un pas **en tenant compte des contacts dans la résolution** :
    /// un sommet en contact est maintenu sur la surface pendant l'itération de
    /// Newton (ensemble actif), ce qui reste stable pour un solide raide et un
    /// grand pas, contrairement à une projection après coup. Le contact des
    /// sommets est inélastique ; le rebond vient de l'élasticité du solide.
    ///
    /// `friction` est le coefficient de Coulomb (`≥ 0`) : il borne la vitesse
    /// tangentielle retirée à un sommet par `μ J / m`, `J` étant la poussée normale
    /// du pas. Retourne le nombre de sommets en contact. Une erreur laisse l'état
    /// inchangé.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_contacts(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        friction: f64,
    ) -> Result<usize, DeformableError> {
        self.step_with_bodies(
            state,
            loads,
            fixed,
            time_step,
            scheme,
            obstacles,
            &mut [],
            friction,
        )
    }

    /// Comme [`Self::step_with_contacts`], avec en plus des **corps rigides
    /// mobiles**. Chaque corps reçoit l'opposé de l'impulsion que ses surfaces
    /// donnent au solide (normale et frottement), avance sous cette impulsion et
    /// sa charge extérieure, puis change de pose. Le solide voit la surface du
    /// corps se déplacer pendant le pas à la vitesse du corps.
    ///
    /// Le couplage est résolu par point fixe sur la vitesse (linéaire, angulaire)
    /// de chaque corps, avec relaxation d'Aitken : un corps léger sur un solide
    /// lourd ne diverge donc pas. L'erreur `NotConverged` signale un point fixe
    /// non atteint (ensemble de contacts qui oscille) ; l'état et les corps sont
    /// alors inchangés.
    ///
    /// **Robustesse.** Un pas qui échoue (`NotConverged`, `InvertedElement`) est
    /// refait en deux demi-pas, récursivement jusqu'à [`MAX_SPLITS`] niveaux
    /// (`2^MAX_SPLITS` sous-pas au plus) : un impact brutal sur un solide mou avec un
    /// pas grossier ne coûte plus la simulation. Si tout échoue, l'état et les corps
    /// sont inchangés.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_bodies(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        bodies: &mut [RigidBody],
        friction: f64,
    ) -> Result<usize, DeformableError> {
        self.step_with_bodies_report(
            state, loads, fixed, time_step, scheme, obstacles, bodies, friction,
        )
        .map(|report| report.touching)
    }

    /// Comme [`Self::step_with_bodies`], et rend aussi le nombre de sous-pas faits.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_bodies_report(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        bodies: &mut [RigidBody],
        friction: f64,
    ) -> Result<StepReport, DeformableError> {
        let (saved_state, saved_bodies) = (state.clone(), bodies.to_vec());
        let result = self.step_split(
            state, loads, fixed, time_step, scheme, obstacles, bodies, friction, MAX_SPLITS,
        );
        if result.is_err() {
            *state = saved_state;
            bodies.clone_from_slice(&saved_bodies);
        }
        result
    }

    #[allow(clippy::too_many_arguments)]
    fn step_split(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        bodies: &mut [RigidBody],
        friction: f64,
        splits: usize,
    ) -> Result<StepReport, DeformableError> {
        let failure = match self.step_once(
            state, loads, fixed, time_step, scheme, obstacles, bodies, friction,
        ) {
            Ok((touching, friction_heat)) => {
                return Ok(StepReport {
                    touching,
                    substeps: 1,
                    friction_heat,
                });
            }
            Err(e @ (DeformableError::NotConverged(_) | DeformableError::InvertedElement(_))) => e,
            Err(other) => return Err(other),
        };
        if splits == 0 {
            return Err(failure);
        }
        // Les demi-pas laissent l'état et les corps à moitié avancés en cas d'échec :
        // l'appelant (`step_with_bodies`) les restaure.
        let half = time_step / 2.0;
        let first = self.step_split(
            state,
            loads,
            fixed,
            half,
            scheme,
            obstacles,
            bodies,
            friction,
            splits - 1,
        )?;
        let second = self.step_split(
            state,
            loads,
            fixed,
            half,
            scheme,
            obstacles,
            bodies,
            friction,
            splits - 1,
        )?;
        let friction_heat = first
            .friction_heat
            .iter()
            .zip(&second.friction_heat)
            .map(|(a, b)| a + b)
            .collect();
        Ok(StepReport {
            touching: second.touching,
            substeps: first.substeps + second.substeps,
            friction_heat,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn step_once(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        bodies: &mut [RigidBody],
        friction: f64,
    ) -> Result<(usize, Vec<f64>), DeformableError> {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(DeformableError::InvalidInput("frottement ≥ 0"));
        }
        let h = time_step;
        let moving = |b: &RigidBody, v: DVec3, w: DVec3| {
            let center = b.center + v * h;
            let orientation = (DQuat::from_scaled_axis(w * h) * b.orientation).normalize();
            (center, orientation)
        };
        // Vitesses supposées de départ : celles de maintenant.
        let mut guess: Vec<[f64; 6]> = bodies
            .iter()
            .map(|b| pack(b.velocity, b.angular_velocity))
            .collect();
        let extent = self
            .mesh
            .rest
            .iter()
            .map(|p| p.abs().max_element())
            .fold(f64::MIN_POSITIVE, f64::max);
        let mut history: Vec<(Vec<f64>, Vec<f64>)> = Vec::new();
        // Quasi-Newton : dernier point, résidu et dérivée, et correction de
        // Broyden accumulée (voir plus bas).
        let mut secant: Option<(Vec<f64>, Vec<f64>, Vec<f64>)> = None;
        let mut correction = vec![0.0; 36 * bodies.len() * bodies.len()];
        let mut result = None;
        // Solution de la passe précédente : point de départ de la suivante.
        let mut warm: Option<Vec<DVec3>> = None;
        for pass_index in 0..BODY_ITERATIONS.max(1) {
            let mut surfaces: Vec<Surface> = obstacles
                .iter()
                .map(|o| Surface {
                    start: *o,
                    end: *o,
                    body: None,
                })
                .collect();
            let mut motions = Vec::with_capacity(bodies.len());
            for (k, b) in bodies.iter().enumerate() {
                let (v, w) = unpack(&guess[k]);
                let (center, orientation) = moving(b, v, w);
                let start = b.obstacles_at(b.center, b.orientation);
                let end = b.obstacles_at(center, orientation);
                for (start, end) in start.into_iter().zip(end) {
                    surfaces.push(Surface {
                        start,
                        end,
                        body: Some(k),
                    });
                }
                motions.push(Motion {
                    velocity: v,
                    angular: w,
                    start: b.center,
                    mass: b.mass,
                    inverse_inertia: b.inverse_inertia_at(b.orientation),
                    free: (
                        b.velocity + b.load * h / b.mass,
                        b.angular_velocity + b.inverse_inertia_at(b.orientation) * (b.torque * h),
                    ),
                });
            }
            let pass = self.contact_pass(
                state,
                loads,
                fixed,
                time_step,
                scheme,
                &surfaces,
                &motions,
                friction,
                warm.as_deref(),
            )?;
            // Passé WARM_PASSES, retour au calcul à froid : le résultat ne dépend
            // plus de l'historique (l'ensemble de contacts d'un départ à chaud peut
            // différer de celui d'un départ à froid et empêcher le point fixe).
            warm = (pass_index < WARM_PASSES).then(|| pass.next.positions.clone());
            // Vitesses obtenues sous les impulsions reçues. Plancher de bruit : Newton
            // s'arrête à `tolérance × étendue` en déplacement, soit cette vitesse sur un
            // pas ; un corps presque au repos ne peut pas être jugé plus finement.
            let noise = 1e-12 + 10.0 * self.tolerance.0 * extent / h;
            let mut worst = 0.0_f64;
            let mut mapped = Vec::with_capacity(bodies.len());
            for (k, b) in bodies.iter().enumerate() {
                let (impulse, angular) = pass.impulses[k];
                let v = b.velocity + (b.load * h + impulse) / b.mass;
                let w = b.angular_velocity
                    + b.inverse_inertia_at(b.orientation) * (b.torque * h + angular);
                let g = pack(v, w);
                let r: [f64; 6] = std::array::from_fn(|i| g[i] - guess[k][i]);
                let scale = noise + 1e-6 * g.iter().map(|c| c.abs()).fold(0.0, f64::max);
                worst = worst.max(r.iter().map(|c| c.abs()).fold(0.0, f64::max) / scale);
                mapped.push((g, r));
            }
            if worst <= 1.0 {
                result = Some((pass, mapped));
                break;
            }
            // Accélération d'Anderson sur l'ensemble des vitesses des corps : les six
            // degrés de liberté d'un corps n'ont pas la même raideur de retour, et un
            // seul coefficient de relaxation par corps (Aitken) ne les convergeait pas
            // tous (boîte large sur une colonne raide : 80 passes sans résultat).
            let x: Vec<f64> = guess.iter().flatten().copied().collect();
            let r: Vec<f64> = mapped.iter().flat_map(|(_, r)| r.iter().copied()).collect();
            // Pas de Newton quand la sensibilité des impulsions est connue : la
            // vitesse obtenue `G(x) = x₀ + M⁻¹ (h F + J(x))` a pour dérivée
            // `M⁻¹ ∂J/∂x`, et l'on résout `(I − M⁻¹ ∂J/∂x) δ = r`. Un contact
            // raide rend cette dérivée très grande : le point fixe accéléré mettait
            // 15 à 25 passes à la deviner (acier sur acier), Newton la connaît.
            //
            // La dérivée calculée ne porte que sur la poussée des sommets tenus
            // (ni pénalité des faces ni frottement) : elle est corrigée de passe
            // en passe par la mise à jour de Broyden (C. G. Broyden, « A class of
            // methods for solving nonlinear simultaneous equations », *Math.
            // Comp.* 19 (1965) 577–593), sur l'écart `C` entre la vraie dérivée de
            // `r` et `M⁻¹ ∂J/∂x − I` : `C += (Δr − B Δx) Δxᵀ / ‖Δx‖²`.
            let newton = pass.jacobian.as_ref().and_then(|jacobian| {
                let size = x.len();
                let base = coupling_matrix(bodies, jacobian);
                if let Some((x_old, r_old, b_old)) = &secant {
                    let dx: Vec<f64> = x.iter().zip(x_old).map(|(a, b)| a - b).collect();
                    let dr: Vec<f64> = r.iter().zip(r_old).map(|(a, b)| a - b).collect();
                    let norm: f64 = dx.iter().map(|d| d * d).sum();
                    if norm > 0.0 {
                        for i in 0..size {
                            let predicted: f64 =
                                (0..size).map(|j| b_old[i * size + j] * dx[j]).sum();
                            let miss = (dr[i] - predicted) / norm;
                            for j in 0..size {
                                correction[i * size + j] += miss * dx[j];
                            }
                        }
                    }
                }
                let b: Vec<f64> = base.iter().zip(&correction).map(|(a, c)| a + c).collect();
                secant = Some((x.clone(), r.clone(), b.clone()));
                solve_dense(size, &b, &r).map(|d| d.into_iter().map(|d| -d).collect::<Vec<f64>>())
            });
            let next = match newton {
                Some(step) => {
                    history.clear();
                    x.iter().zip(&step).map(|(x, d)| x + d).collect()
                }
                None => anderson(&mut history, &x, &r),
            };
            for (k, chunk) in next.as_chunks::<6>().0.iter().enumerate() {
                guess[k] = *chunk;
            }
        }
        let (pass, mapped) = result.ok_or(DeformableError::NotConverged("couplage rigide"))?;
        for (k, (b, (g, _))) in bodies.iter_mut().zip(&mapped).enumerate() {
            let (v, w) = unpack(g);
            let (center, orientation) = moving(b, v, w);
            // Le moment cinétique `L = I ω` ne varie que des moments reçus : la vitesse
            // angulaire finale s'en déduit avec l'inertie de la nouvelle orientation
            // (terme gyroscopique, au premier ordre en `h`). Corrigé après le point
            // fixe : l'y mettre le rendait moins régulier, et il ne change `ω` que d'un
            // ordre `h ω²`.
            let momentum = b.spin_momentum() + b.torque * h + pass.impulses[k].1;
            b.velocity = v;
            b.center = center;
            b.orientation = orientation;
            b.angular_velocity = b.inverse_inertia_at(orientation) * momentum;
        }
        *state = pass.next;
        Ok((pass.touching, pass.friction_heat))
    }

    /// Un pas du solide avec des surfaces dont le mouvement est supposé connu.
    #[allow(clippy::too_many_arguments)]
    fn contact_pass(
        &self,
        state: &State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        surfaces: &[Surface],
        motions: &[Motion],
        friction: f64,
        warm: Option<&[DVec3]>,
    ) -> Result<Pass, DeformableError> {
        let n = state.positions.len();
        self.check(&state.positions)?;
        let h = time_step;
        let closest = |p: DVec3, at_end: bool| {
            surfaces
                .iter()
                .enumerate()
                .map(|(k, s)| {
                    let obstacle = if at_end { &s.end } else { &s.start };
                    let (d, normal) = obstacle.signed_distance(p);
                    (d, normal, k)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let speed_of = |surface: usize, p: DVec3| {
            surfaces[surface]
                .body
                .map_or(DVec3::ZERO, |k| motions[k].at(p))
        };
        // Ensemble actif de départ : sommets sur une surface (ou dedans).
        let mut active: Vec<Option<Held>> = state
            .positions
            .iter()
            .map(|p| {
                closest(*p, false)
                    .filter(|(d, _, _)| *d <= 1e-12)
                    .map(|(_, normal, surface)| Held {
                        normal,
                        shift: speed_of(surface, *p).dot(normal) * h,
                        surface,
                    })
            })
            .collect();
        let started: Vec<bool> = active.iter().map(Option::is_some).collect();
        let ends: Vec<Obstacle> = surfaces.iter().map(|s| s.end).collect();
        let gaps = if self.face_stiffness > 0.0 {
            // Plafond par corps (toutes ses formes ensemble) : groupe `k + 1`, `0` pour
            // les obstacles fixes.
            let caps: Vec<(usize, f64)> = surfaces
                .iter()
                .map(|s| {
                    s.body.map_or((0, f64::INFINITY), |k| {
                        (k + 1, BODY_STIFFNESS_LIMIT * motions[k].mass / (h * h))
                    })
                })
                .collect();
            self.face_gaps(&state.positions, &ends, &caps)
        } else {
            Vec::new()
        };
        let mut result = None;
        let mut reactions = Vec::new();
        let mut warm = warm.map(<[DVec3]>::to_vec);
        for _ in 0..CONTACT_ROUNDS {
            let mut trial = state.clone();
            let held: Vec<Option<(DVec3, f64)>> = active
                .iter()
                .map(|a| a.map(|a| (a.normal, a.shift)))
                .collect();
            let forces = self.step_constrained(
                &mut trial,
                loads,
                fixed,
                h,
                scheme,
                &held,
                warm.as_deref(),
                (!gaps.is_empty()).then_some(&gaps[..]),
            )?;
            warm = Some(trial.positions.clone());
            let scale = forces.iter().map(|f| f.length()).fold(0.0, f64::max);
            let mut changed = false;
            for i in 0..n {
                match active[i] {
                    None => {
                        if let Some((d, normal, surface)) = closest(trial.positions[i], true)
                            && d < -1e-12
                        {
                            // Le sommet est ramené sur la surface en fin de pas.
                            active[i] = Some(Held {
                                normal,
                                shift: normal.dot(trial.positions[i] - state.positions[i]) - d,
                                surface,
                            });
                            changed = true;
                        }
                    }
                    Some(held) => {
                        // Un sommet qui tirait sur la surface la quitte (seulement
                        // ceux qui y étaient au départ : pas de va-et-vient).
                        if started[i] && forces[i].dot(held.normal) > 1e-9 * scale {
                            active[i] = None;
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                result = Some(trial);
                reactions = forces;
                break;
            }
        }
        let mut next = result.ok_or(DeformableError::NotConverged("ensemble de contacts"))?;
        // Frottement de Coulomb des sommets tenus sur la surface : la poussée normale
        // (impulsion `J`, déduite de la réaction `−n·F`) borne la quantité de mouvement tangentielle
        // retirée, `μ J / m` en vitesse, relativement à la surface. Les impulsions
        // reçues par les corps sont celles que reçoivent les sommets, changées de signe.
        let masses = self.masses();
        // Impulsion d'un résidu `F` : `m (v' − v)` vaut `h F` en Euler implicite, mais
        // `h F / 2` en trapèzes, dont l'équation est multipliée par deux.
        let reaction_time = match scheme {
            Scheme::BackwardEuler => h,
            Scheme::Trapezoidal => 0.5 * h,
        };
        // Frottement dans la réponse du solide (ADR 0026) quand le maillage a une factorisation
        // directe ; sinon, la correction de vitesse par sommet.
        let delassus = friction > 0.0 && self.friction_in_the_solve(h, scheme);
        let mut pending: Vec<Frictional> = Vec::new();
        let mut owners: Vec<(usize, DVec3)> = Vec::new();
        let mut impulses = vec![(DVec3::ZERO, DVec3::ZERO); motions.len()];
        let mut friction_heat = vec![0.0; n];
        for i in 0..n {
            let Some(held) = active[i] else { continue };
            let mut push = (-reactions[i].dot(held.normal)).max(0.0) * reaction_time;
            if scheme == Scheme::Trapezoidal {
                // Les trapèzes donnent `2 d / h − v₀` au sommet tenu, qui oscillerait
                // autour de la vitesse `d / h` de la surface. `step_constrained` la lui
                // donne : c'est une impulsion, que le corps doit recevoir aussi. Bornée
                // par la poussée, elle ne tire jamais et s'annule quand le sommet
                // décolle (sinon le point fixe sur les corps saute à cet instant).
                let full = masses[i] * (state.velocities[i].dot(held.normal) - held.shift / h);
                let kept = full.clamp(-push, push);
                next.velocities[i] += held.normal * ((kept - full) / masses[i]);
                push += kept;
            }
            let mut on_node = held.normal * push;
            if delassus {
                let relative = next.velocities[i];
                pending.push(Frictional {
                    nodes: vec![(i, 1.0)],
                    normal: held.normal,
                    limit: friction * push,
                    velocity: relative,
                });
                owners.push((held.surface, next.positions[i]));
            } else if friction > 0.0 {
                let relative = next.velocities[i] - speed_of(held.surface, state.positions[i]);
                let tangential = relative - held.normal * relative.dot(held.normal);
                let speed = tangential.length();
                if speed > 0.0 {
                    let removed = (friction * push / masses[i]).min(speed);
                    let change = -tangential * (removed / speed);
                    next.velocities[i] += change;
                    on_node += change * masses[i];
                    friction_heat[i] += 0.5 * masses[i] * removed * (2.0 * speed - removed);
                }
            }
            if let Some(k) = surfaces[held.surface].body {
                let lever = next.positions[i] - motions[k].end(h);
                impulses[k].0 -= on_node;
                impulses[k].1 -= lever.cross(on_node);
            }
        }
        let jacobian = if motions.is_empty() {
            None
        } else {
            self.impulse_jacobian(
                state,
                &next,
                fixed,
                (h, reaction_time),
                scheme,
                (&active, &reactions),
                surfaces,
                motions,
            )?
        };
        // Dernière correction de position (sommets entrés dans un obstacle).
        // Faces (pénalité) : poussée normale `κ S · pénétration`, et frottement de
        // Coulomb sur la vitesse tangentielle du point d'échantillonnage, borné par
        // `μ J` (`J` : impulsion normale du pas) comme pour les sommets tenus. La
        // vitesse retirée au point est répartie sur les trois sommets (poids
        // barycentriques) ; les corps reçoivent l'opposé.
        if !gaps.is_empty() {
            for c in self.penalty_contacts(&next.positions, &gaps) {
                let sample = c.sample;
                let point: DVec3 = sample
                    .nodes
                    .iter()
                    .zip(&sample.weights)
                    .map(|(node, w)| next.positions[*node] * *w)
                    .sum();
                let push = c.force * h;
                let mut on_solid = c.normal * push;
                if delassus {
                    let velocity: DVec3 = sample
                        .nodes
                        .iter()
                        .zip(&sample.weights)
                        .map(|(node, w)| next.velocities[*node] * *w)
                        .sum();
                    pending.push(Frictional {
                        nodes: sample
                            .nodes
                            .iter()
                            .copied()
                            .zip(sample.weights.iter().copied())
                            .collect(),
                        normal: c.normal,
                        limit: friction * push,
                        velocity,
                    });
                    owners.push((c.surface, point));
                } else if friction > 0.0 {
                    let velocity: DVec3 = sample
                        .nodes
                        .iter()
                        .zip(&sample.weights)
                        .map(|(node, w)| next.velocities[*node] * *w)
                        .sum();
                    let relative = velocity - speed_of(c.surface, point);
                    let tangential = relative - c.normal * relative.dot(c.normal);
                    let speed = tangential.length();
                    if speed > 0.0 {
                        // Masse vue par le point : `1 / Σ wᵢ² / mᵢ`.
                        let effective = 1.0
                            / sample
                                .nodes
                                .iter()
                                .zip(&sample.weights)
                                .map(|(node, w)| w * w / masses[*node])
                                .sum::<f64>();
                        let removed = (friction * push / effective).min(speed);
                        let impulse = -tangential * (effective * removed / speed);
                        for (node, w) in sample.nodes.iter().zip(&sample.weights) {
                            next.velocities[*node] += impulse * (*w / masses[*node]);
                        }
                        on_solid += impulse;
                        let energy = 0.5 * effective * removed * (2.0 * speed - removed);
                        for (node, w) in sample.nodes.iter().zip(&sample.weights) {
                            friction_heat[*node] += energy * *w;
                        }
                    }
                }
                if let Some(k) = surfaces[c.surface].body {
                    impulses[k].0 -= on_solid;
                    impulses[k].1 -= (point - motions[k].end(h)).cross(on_solid);
                }
            }
        }
        if !pending.is_empty() {
            let normals: Vec<Option<(DVec3, f64)>> = active
                .iter()
                .map(|a| a.map(|a| (a.normal, a.shift)))
                .collect();
            let extent = self
                .mesh
                .rest
                .iter()
                .map(|p| p.abs().max_element())
                .fold(f64::MIN_POSITIVE, f64::max);
            let noise = 1e-12 + 10.0 * self.tolerance.0 * extent / h;
            // Le frottement est résolu avec le recul des corps : à partir de la vitesse qu'ils
            // auraient sans lui, sous les poussées de ce passage. Résolu contre la vitesse
            // supposée, il changeait brutalement de sens dès qu'elle franchissait celle du
            // solide, et le point fixe sautait d'un côté à l'autre d'un contact raide.
            for (contact, (surface, point)) in pending.iter_mut().zip(&owners) {
                if let Some(k) = surfaces[*surface].body {
                    let motion = &motions[k];
                    let (v, w) = motion.free;
                    contact.velocity -=
                        v + w.cross(*point - motion.start) + motion.change(impulses[k], *point);
                }
                let along = contact.normal * contact.velocity.dot(contact.normal);
                contact.velocity -= along;
            }
            let recoil = |from: usize, to: usize, impulse: DVec3| {
                let ((surface, point), (other, at)) = (owners[from], owners[to]);
                match (surfaces[surface].body, surfaces[other].body) {
                    (Some(k), Some(l)) if k == l => {
                        let moment = (point - motions[k].end(h)).cross(impulse);
                        motions[k].change((impulse, moment), at)
                    }
                    _ => DVec3::ZERO,
                }
            };
            if let Some(solved) = self.solve_friction(
                &mut next, &pending, fixed, &normals, h, scheme, noise, recoil,
            )? {
                for (impulse, (surface, point)) in solved.impulses.iter().zip(&owners) {
                    if let Some(k) = surfaces[*surface].body {
                        impulses[k].0 -= *impulse;
                        impulses[k].1 -= (*point - motions[k].end(h)).cross(*impulse);
                    }
                }
                for (total, heat) in friction_heat.iter_mut().zip(&solved.heat) {
                    *total += heat;
                }
            }
        }
        self.collide(&mut next, &ends, friction, 0.0)?;
        let touching = active.iter().filter(|a| a.is_some()).count();
        Ok(Pass {
            next,
            touching,
            impulses,
            jacobian,
            friction_heat,
        })
    }

    /// Dérivée des impulsions des corps par rapport à leurs vitesses supposées
    /// (voir [`Pass::jacobian`]). Une vitesse `(v, ω)` du corps impose au sommet
    /// tenu `i` le déplacement normal `sᵢ = h nᵢ · (v + ω × (pᵢ − c))` ; la
    /// réaction répond par [`Solid::reaction_sensitivity`], et l'impulsion reçue par
    /// le corps vaut `nᵢ (nᵢ · Rᵢ) τ` (`τ` : durée de la réaction) pour un sommet
    /// qui pousse.
    #[allow(clippy::too_many_arguments)]
    fn impulse_jacobian(
        &self,
        state: &State,
        next: &State,
        fixed: &[(usize, [bool; 3])],
        (h, reaction_time): (f64, f64),
        scheme: Scheme,
        (active, reactions): (&[Option<Held>], &[DVec3]),
        surfaces: &[Surface],
        motions: &[Motion],
    ) -> Result<Option<Vec<f64>>, DeformableError> {
        let n = state.positions.len();
        let bodies = motions.len();
        let owner = |i: usize| active[i].and_then(|held| surfaces[held.surface].body);
        let unit = |e: usize| DVec3::AXES[e % 3];
        // Champ de déplacements imposés de chaque vitesse unité de chaque corps.
        let pushes: Vec<Vec<DVec3>> = (0..6 * bodies)
            .map(|column| {
                let (k, e) = (column / 6, column % 6);
                (0..n)
                    .map(|i| match (active[i], owner(i)) {
                        (Some(held), Some(body)) if body == k => {
                            let arm = state.positions[i] - motions[k].start;
                            let speed = if e < 3 { unit(e) } else { unit(e).cross(arm) };
                            held.normal * (h * held.normal.dot(speed))
                        }
                        _ => DVec3::ZERO,
                    })
                    .collect()
            })
            .collect();
        if pushes.iter().all(|w| w.iter().all(|v| *v == DVec3::ZERO)) {
            return Ok(None);
        }
        let normals: Vec<Option<(DVec3, f64)>> = active
            .iter()
            .map(|a| a.map(|a| (a.normal, a.shift)))
            .collect();
        let Some(changes) =
            self.reaction_sensitivity(&next.positions, fixed, h, scheme, &normals, &pushes)?
        else {
            return Ok(None);
        };
        let size = 6 * bodies;
        let mut jacobian = vec![0.0; size * size];
        for (column, change) in changes.iter().enumerate() {
            for i in 0..n {
                let (Some(held), Some(k)) = (active[i], owner(i)) else {
                    continue;
                };
                if reactions[i].dot(held.normal) >= 0.0 {
                    continue;
                }
                let along = held.normal * (held.normal.dot(change[i]) * reaction_time);
                let lever = next.positions[i] - motions[k].end(h);
                let angular = lever.cross(along);
                for axis in 0..3 {
                    jacobian[(6 * k + axis) * size + column] += along[axis];
                    jacobian[(6 * k + 3 + axis) * size + column] += angular[axis];
                }
            }
        }
        Ok(Some(jacobian))
    }

    /// Résout les contacts de l'état avec des obstacles fixes. `friction` est le
    /// coefficient de Coulomb (`≥ 0`), `restitution` celui de Newton (`0..=1`).
    /// Retourne le nombre de sommets corrigés.
    pub fn collide(
        &self,
        state: &mut State,
        obstacles: &[Obstacle],
        friction: f64,
        restitution: f64,
    ) -> Result<usize, DeformableError> {
        self.check(&state.positions)?;
        if state.velocities.len() != state.positions.len()
            || !state.velocities.iter().all(|v| v.is_finite())
        {
            return Err(DeformableError::InvalidInput(
                "vitesses : une par sommet, valeurs finies",
            ));
        }
        if !(friction.is_finite() && friction >= 0.0 && (0.0..=1.0).contains(&restitution)) {
            return Err(DeformableError::InvalidInput(
                "frottement ≥ 0 et restitution dans [0, 1]",
            ));
        }
        let mut corrected = 0;
        for (x, v) in state.positions.iter_mut().zip(&mut state.velocities) {
            let mut touched = false;
            for obstacle in obstacles {
                let (distance, normal) = obstacle.signed_distance(*x);
                if distance >= 0.0 {
                    continue;
                }
                touched = true;
                *x -= normal * distance;
                let approach = v.dot(normal);
                if approach < 0.0 {
                    let tangent = *v - normal * approach;
                    let speed = tangent.length();
                    // Impulsion normale par masse : `(1 + e) |v_n|` ; Coulomb borne
                    // la perte de vitesse tangente.
                    let cut = friction * (1.0 + restitution) * -approach;
                    let kept = if speed > cut { 1.0 - cut / speed } else { 0.0 };
                    *v = tangent * kept - normal * (restitution * approach);
                }
            }
            if touched {
                corrected += 1;
            }
        }
        Ok(corrected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Dérivée des impulsions d'un corps par rapport à sa vitesse supposée :
    /// sans frottement ni pénalité des faces, elle est exacte. Comparée à une
    /// différence finie centrée, pour une boîte posée sur une colonne raide.
    #[test]
    fn the_impulse_jacobian_matches_a_finite_difference() {
        let mesh = TetMesh::block(DVec3::new(0.2, 0.2, 1.0), (2, 2, 6)).unwrap();
        let column = Solid::new(mesh, crate::Material::new(1e10, 0.3, 2000.0).unwrap())
            .with_face_stiffness(0.0)
            .unwrap();
        assert!(column.direct.is_some());
        let state = column.rest_state();
        let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
            .filter(|&i| state.positions[i].z.abs() < 1e-12)
            .map(|i| (i, [true; 3]))
            .collect();
        let loads = vec![DVec3::ZERO; state.positions.len()];
        let body = RigidBody::new(
            engine_core::Primitive::Box {
                half: DVec3::new(0.15, 0.15, 0.1),
            },
            50.0,
            DVec3::new(0.1, 0.1, 1.1),
        )
        .unwrap();
        let h = 1e-3;
        let pass = |v: DVec3, w: DVec3| {
            let center = body.center + v * h;
            let orientation = (DQuat::from_scaled_axis(w * h) * body.orientation).normalize();
            let surfaces: Vec<Surface> = body
                .obstacles_at(body.center, body.orientation)
                .into_iter()
                .zip(body.obstacles_at(center, orientation))
                .map(|(start, end)| Surface {
                    start,
                    end,
                    body: Some(0),
                })
                .collect();
            let motions = [Motion {
                velocity: v,
                angular: w,
                start: body.center,
                mass: body.mass,
                inverse_inertia: body.inverse_inertia_at(body.orientation),
                free: (v, w),
            }];
            column
                .contact_pass(
                    &state,
                    &loads,
                    &fixed,
                    h,
                    Scheme::BackwardEuler,
                    &surfaces,
                    &motions,
                    0.0,
                    None,
                )
                .unwrap()
        };
        let (v, w) = (DVec3::new(0.0, 0.0, -0.05), DVec3::new(0.02, -0.01, 0.0));
        let base = pass(v, w);
        assert_eq!(base.touching, 9, "les neuf sommets du dessus sont tenus");
        let jacobian = base.jacobian.expect("factorisation directe");
        let epsilon = 1e-6;
        for column in [2, 3, 4] {
            let unit = |e: usize| if column == e { epsilon } else { 0.0 };
            let dv = DVec3::new(unit(0), unit(1), unit(2));
            let dw = DVec3::new(unit(3), unit(4), unit(5));
            let (plus, minus) = (pass(v + dv, w + dw), pass(v - dv, w - dw));
            assert_eq!((plus.touching, minus.touching), (9, 9));
            for row in 0..6 {
                let pick = |p: &Pass| {
                    let (linear, angular) = p.impulses[0];
                    if row < 3 {
                        linear[row]
                    } else {
                        angular[row - 3]
                    }
                };
                let difference = (pick(&plus) - pick(&minus)) / (2.0 * epsilon);
                let exact = jacobian[row * 6 + column];
                let scale = jacobian.iter().map(|x| x.abs()).fold(0.0, f64::max);
                assert!(
                    (difference - exact).abs() <= 1e-5 * scale,
                    "({row}, {column}) : {difference} contre {exact}"
                );
            }
        }
    }

    /// `face_gaps` avant le filtre des obstacles proches : chaque point de chaque
    /// sous-triangle parcourt tous les obstacles. Référence du test d'égalité.
    fn face_gaps_all(
        solid: &Solid,
        x: &[DVec3],
        surfaces: &[Obstacle],
        caps: &[(usize, f64)],
    ) -> Vec<Option<Gap>> {
        let mut gaps = Vec::new();
        for face in solid.samples.as_chunks::<3>().0 {
            let nodes = face[0].nodes;
            let corners = nodes.map(|node| x[node]);
            let face_area = face.iter().map(|s| s.area).sum::<f64>();
            let bary = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let mut leaves = Vec::new();
            let mut stack = vec![(bary, 0u32)];
            while let Some((triangle, depth)) = stack.pop() {
                let point = |b: [f64; 3]| corners[0] * b[0] + corners[1] * b[1] + corners[2] * b[2];
                let p = triangle.map(point);
                let edge = longest_edge(p);
                let centre = (p[0] + p[1] + p[2]) / 3.0;
                let split = depth < MAX_REFINEMENT
                    && surfaces.iter().any(|s| {
                        let size = s.contact_scale();
                        size.is_finite()
                            && size > 0.0
                            && edge > size
                            && s.signed_distance(centre).0 < edge
                    });
                if !split {
                    leaves.push((triangle, depth));
                    continue;
                }
                let mid = |i: usize, j: usize| -> [f64; 3] {
                    std::array::from_fn(|k| 0.5 * (triangle[i][k] + triangle[j][k]))
                };
                let (ab, bc, ca) = (mid(0, 1), mid(1, 2), mid(2, 0));
                stack.push(([ab, bc, ca], depth + 1));
                stack.push(([ca, bc, triangle[2]], depth + 1));
                stack.push(([ab, triangle[1], bc], depth + 1));
                stack.push(([triangle[0], ab, ca], depth + 1));
            }
            for (triangle, depth) in leaves {
                let area = face_area / 4f64.powi(depth as i32);
                for gauss in GAUSS {
                    let weights: [f64; 3] = std::array::from_fn(|k| {
                        triangle
                            .iter()
                            .zip(gauss)
                            .map(|(corner, g)| corner[k] * g)
                            .sum()
                    });
                    let point: DVec3 = nodes
                        .iter()
                        .zip(&weights)
                        .map(|(node, w)| x[*node] * *w)
                        .sum();
                    let sample = Sample {
                        nodes,
                        weights,
                        area: area / 3.0,
                    };
                    gaps.push(
                        surfaces
                            .iter()
                            .enumerate()
                            .map(|(k, s)| (k, s.signed_distance(point)))
                            .min_by(|a, b| a.1.0.total_cmp(&b.1.0))
                            .map(|(surface, (distance, normal))| Gap {
                                sample,
                                surface,
                                normal,
                                offset: distance - normal.dot(point),
                                group: caps[surface].0,
                                cap: caps[surface].1,
                            }),
                    );
                }
            }
        }
        gaps
    }

    /// Bits d'un écart, pour une égalité exacte.
    fn gap_bits(gap: &Option<Gap>) -> Option<Vec<u64>> {
        gap.map(|g| {
            let mut bits: Vec<u64> = g.sample.weights.map(f64::to_bits).to_vec();
            bits.extend(g.sample.nodes.map(|n| n as u64));
            bits.extend([g.sample.area, g.offset, g.cap].map(f64::to_bits));
            bits.extend(g.normal.to_array().map(f64::to_bits));
            bits.extend([g.surface as u64, g.group as u64]);
            bits
        })
    }

    /// Le filtre des obstacles proches ne change rien : mêmes points, mêmes
    /// surfaces les plus proches, au bit près, qu'en parcourant tous les obstacles
    /// (300 obstacles de toutes formes, près de la face du dessus ou loin).
    #[test]
    fn filtering_nearby_obstacles_gives_the_same_face_gaps() {
        let mesh = TetMesh::block(DVec3::new(1.0, 1.0, 0.3), (6, 6, 2)).unwrap();
        let solid = Solid::new(mesh, crate::Material::new(1e6, 0.3, 300.0).unwrap());
        let x = solid.rest_state().positions;
        let mut seed = 11_u64;
        let mut uniform = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1_u64 << 53) as f64
        };
        let mut surfaces = vec![Obstacle::plane(DVec3::ZERO, DVec3::Z).unwrap()];
        for k in 0..300 {
            let center = DVec3::new(
                uniform() * 1.4 - 0.2,
                uniform() * 1.4 - 0.2,
                0.3 + (uniform() - 0.3) * if k % 10 == 0 { 2.0 } else { 0.1 },
            );
            let size = 0.005 + 0.05 * uniform();
            let orientation = DQuat::from_euler(
                glam::EulerRot::XYZ,
                uniform() * 3.0,
                uniform() * 3.0,
                uniform() * 3.0,
            );
            surfaces.push(match k % 4 {
                0 => Obstacle::Sphere {
                    center,
                    radius: size,
                },
                1 => Obstacle::Capsule {
                    center,
                    half_length: 2.0 * size,
                    radius: size,
                    orientation,
                },
                2 => Obstacle::Cylinder {
                    center,
                    half_height: size,
                    radius: 1.5 * size,
                    orientation,
                },
                _ => Obstacle::Box {
                    center,
                    half: DVec3::new(size, 2.0 * size, 0.5 * size),
                    orientation,
                },
            });
        }
        let caps: Vec<(usize, f64)> = (0..surfaces.len()).map(|k| (k, 1.0)).collect();
        let fast = solid.face_gaps(&x, &surfaces, &caps);
        let slow = face_gaps_all(&solid, &x, &surfaces, &caps);
        assert!(
            slow.len() > 3 * solid.samples.len(),
            "presque aucun raffinement"
        );
        assert_eq!(fast.len(), slow.len());
        for (a, b) in fast.iter().zip(&slow) {
            assert_eq!(gap_bits(a), gap_bits(b));
        }
    }

    #[test]
    fn anderson_converges_a_fixed_point_with_very_different_gains() {
        // `x ← x + (b − A x)` avec `A = diag(1, 10, 50)` : un coefficient de relaxation
        // unique (même optimal) laisse un mode divergent ou lent ; Anderson converge.
        let a = [1.0, 10.0, 50.0];
        let b = [1.0, -2.0, 0.5];
        let mut x = vec![0.0; 3];
        let mut history = Vec::new();
        for _ in 0..30 {
            let r: Vec<f64> = (0..3).map(|i| b[i] - a[i] * x[i]).collect();
            if r.iter().all(|c| c.abs() < 1e-9) {
                break;
            }
            x = anderson(&mut history, &x, &r);
        }
        for i in 0..3 {
            assert!((x[i] - b[i] / a[i]).abs() < 1e-8, "{i} : {}", x[i]);
        }
    }

    #[test]
    fn the_refined_triangles_tile_the_face_and_stay_near_the_obstacle() {
        let corners = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.2, 0.0, 0.0),
            DVec3::new(0.0, 0.2, 0.0),
        ];
        // Aucun obstacle fin : la face reste entière.
        let plane = Obstacle::plane(DVec3::Z, DVec3::new(0.0, 0.0, -1.0)).unwrap();
        assert_eq!(refine_face(corners, &[plane]).len(), 1);
        // Petite boule posée près du coin : la face est recouverte exactement (somme
        // des `4^-profondeur` égale à 1) et l'essentiel des sous-triangles est près d'elle.
        let ball = Obstacle::Sphere {
            center: DVec3::new(0.03, 0.03, 0.001),
            radius: 0.001,
        };
        let leaves = refine_face(corners, &[ball]);
        let covered: f64 = leaves.iter().map(|(_, d)| 4f64.powi(-(*d as i32))).sum();
        assert!((covered - 1.0).abs() < 1e-12, "{covered}");
        let deepest = leaves.iter().map(|(_, d)| *d).max().unwrap();
        assert!(deepest >= 7, "profondeur {deepest}");
        // `O(profondeur)` triangles, pas `4^profondeur`.
        assert!(leaves.len() < 600, "{} sous-triangles", leaves.len());
        for (t, _) in &leaves {
            for corner in t {
                assert!((corner.iter().sum::<f64>() - 1.0).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn signed_distances_match_the_geometry() {
        let plane = Obstacle::plane(DVec3::new(0.0, 0.0, 1.0), DVec3::new(0.0, 0.0, 3.0)).unwrap();
        let (d, n) = plane.signed_distance(DVec3::new(5.0, 2.0, 1.5));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::Z);
        let sphere = Obstacle::Sphere {
            center: DVec3::ZERO,
            radius: 2.0,
        };
        let (d, n) = sphere.signed_distance(DVec3::new(3.0, 0.0, 0.0));
        assert!((d - 1.0).abs() <= 1e-15 && n == DVec3::X);
        assert!((sphere.signed_distance(DVec3::new(0.0, 1.0, 0.0)).0 + 1.0).abs() <= 1e-15);
        let cube = Obstacle::Box {
            center: DVec3::ZERO,
            half: DVec3::ONE,
            orientation: DQuat::IDENTITY,
        };
        // Face, arête, sommet, intérieur.
        assert!((cube.signed_distance(DVec3::new(2.0, 0.0, 0.0)).0 - 1.0).abs() <= 1e-15);
        let (d, _) = cube.signed_distance(DVec3::new(2.0, 2.0, 0.0));
        assert!((d - 2.0_f64.sqrt()).abs() <= 1e-15);
        let (d, _) = cube.signed_distance(DVec3::new(2.0, 2.0, 2.0));
        assert!((d - 3.0_f64.sqrt()).abs() <= 1e-15);
        let (d, n) = cube.signed_distance(DVec3::new(0.9, 0.0, 0.0));
        assert!((d + 0.1).abs() <= 1e-15 && n == DVec3::X);
        // Boîte tournée de 45° autour de z : le coin pointe vers x.
        let turned = Obstacle::Box {
            center: DVec3::ZERO,
            half: DVec3::ONE,
            orientation: DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4),
        };
        let (d, _) = turned.signed_distance(DVec3::new(3.0, 0.0, 0.0));
        assert!((d - (3.0 - 2.0_f64.sqrt())).abs() <= 1e-14);
    }

    #[test]
    fn capsule_and_cylinder_distances_match_the_geometry() {
        let capsule = Obstacle::Capsule {
            center: DVec3::ZERO,
            half_length: 1.0,
            radius: 0.5,
            orientation: DQuat::IDENTITY,
        };
        // Calotte, flanc, intérieur.
        let (d, n) = capsule.signed_distance(DVec3::new(0.0, 0.0, 2.0));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::Z);
        let (d, n) = capsule.signed_distance(DVec3::new(1.0, 0.0, 0.3));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::X);
        assert!((capsule.signed_distance(DVec3::new(0.2, 0.0, 0.0)).0 + 0.3).abs() <= 1e-15);
        // Couchée par une rotation de 90° autour de y : l'axe devient x.
        let lying = Obstacle::Capsule {
            center: DVec3::ZERO,
            half_length: 1.0,
            radius: 0.5,
            orientation: DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2),
        };
        assert!((lying.signed_distance(DVec3::new(2.0, 0.0, 0.0)).0 - 0.5).abs() <= 1e-14);
        let cylinder = Obstacle::Cylinder {
            center: DVec3::ZERO,
            half_height: 1.0,
            radius: 0.5,
            orientation: DQuat::IDENTITY,
        };
        // Face, flanc, arête, intérieur.
        let (d, n) = cylinder.signed_distance(DVec3::new(0.1, 0.0, 3.0));
        assert!((d - 2.0).abs() <= 1e-15 && n == DVec3::Z);
        let (d, n) = cylinder.signed_distance(DVec3::new(2.0, 0.0, 0.5));
        assert!((d - 1.5).abs() <= 1e-15 && n == DVec3::X);
        let (d, _) = cylinder.signed_distance(DVec3::new(1.5, 0.0, 2.0));
        assert!((d - 2.0_f64.sqrt()).abs() <= 1e-15);
        let (d, n) = cylinder.signed_distance(DVec3::new(0.4, 0.0, 0.0));
        assert!((d + 0.1).abs() <= 1e-15 && n == DVec3::X);
    }

    #[test]
    fn invalid_planes_are_refused() {
        assert!(Obstacle::plane(DVec3::ZERO, DVec3::ZERO).is_err());
        assert!(Obstacle::plane(DVec3::NAN, DVec3::Z).is_err());
    }
}
