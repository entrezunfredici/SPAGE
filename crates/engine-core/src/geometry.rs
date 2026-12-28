//! Écart entre deux pièces (GJK, EPA) et instant de leur premier contact.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use glam::{DMat3, DQuat, DVec3};

use crate::Shape;

/// Pièce convexe ou plan, placée dans le monde.
#[derive(Clone, Copy)]
pub(crate) struct Piece<'a> {
    pub(crate) shape: &'a dyn Shape,
    pub(crate) center: DVec3,
    pub(crate) rotation: DQuat,
    /// [`extent`] de la forme, calculé une seule fois par l'appelant.
    pub(crate) size: f64,
}

impl Piece<'_> {
    /// Point du cœur le plus loin dans une direction du monde, relatif au centre.
    pub(crate) fn support(&self, direction: DVec3) -> DVec3 {
        self.rotation
            * self
                .shape
                .support(self.rotation.inverse() * direction)
                .unwrap_or_default()
    }

    /// Normale d'un plan, dans le monde.
    pub(crate) fn plane_normal(&self) -> Option<DVec3> {
        self.shape
            .plane_normal()
            .map(|normal| self.rotation * normal)
    }
}

/// Écart signé (négatif : recouvrement) et normale unitaire de `b` vers `a`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Gap {
    pub(crate) distance: f64,
    pub(crate) normal: DVec3,
}

/// Boîte englobante alignée sur les axes.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Bounds {
    pub(crate) min: DVec3,
    pub(crate) max: DVec3,
}

impl Bounds {
    /// Boîte d'une pièce centrée à l'origine ; infinie pour un plan.
    pub(crate) fn of(shape: &dyn Shape, rotation: DQuat) -> Self {
        let rounding = shape.rounding();
        let reach = |axis: DVec3| {
            shape
                .support(rotation.inverse() * axis)
                .map_or(f64::INFINITY, |point| {
                    (rotation * point).dot(axis) + rounding
                })
        };
        Self {
            min: -DVec3::new(reach(-DVec3::X), reach(-DVec3::Y), reach(-DVec3::Z)),
            max: DVec3::new(reach(DVec3::X), reach(DVec3::Y), reach(DVec3::Z)),
        }
    }

    /// Boîte balayée entre deux centres, élargie de `margin`.
    pub(crate) fn swept(self, from: DVec3, to: DVec3, margin: f64) -> Self {
        Self {
            min: self.min + from.min(to) - DVec3::splat(margin),
            max: self.max + from.max(to) + DVec3::splat(margin),
        }
    }

    pub(crate) fn overlaps(&self, other: &Self) -> bool {
        self.min.cmple(other.max).all() && other.min.cmple(self.max).all()
    }

    /// Demi-plus-grand côté ; infini pour un plan.
    pub(crate) fn size(&self) -> f64 {
        0.5 * (self.max - self.min).max_element()
    }
}

/// Demi-plus-grand côté d'une forme dans son repère ; infini pour un plan.
pub(crate) fn extent(shape: &dyn Shape) -> f64 {
    Bounds::of(shape, DQuat::IDENTITY).size()
}

/// Longueur de référence d'une paire, pour des tolérances sans échelle fixe, à
/// partir des [`extent`] des deux formes.
pub(crate) fn scale(a: f64, b: f64) -> f64 {
    let size = a.min(b);
    if size.is_finite() && size > 0.0 {
        size
    } else {
        1.0
    }
}

/// Séparation de `a` et `b` le long de la direction unitaire `normal`, de `b` vers
/// `a` : jamais plus que leur écart. `-∞` si un plan n'a pas cette normale.
pub(crate) fn along(a: Piece<'_>, b: Piece<'_>, normal: DVec3) -> f64 {
    let reach = |piece: Piece<'_>, toward: DVec3| match piece.plane_normal() {
        Some(up) if up.dot(toward) > 1.0 - 1e-15 => 0.0,
        Some(_) => f64::INFINITY,
        None => piece.support(toward).dot(toward) + piece.shape.rounding(),
    };
    normal.dot(a.center - b.center) - reach(a, -normal) - reach(b, normal)
}

/// `None` pour deux plans.
pub(crate) fn gap(a: Piece<'_>, b: Piece<'_>) -> Option<Gap> {
    match (a.plane_normal(), b.plane_normal()) {
        (Some(_), Some(_)) => None,
        (None, Some(normal)) => {
            a.shape.support(DVec3::X)?;
            let deepest = a.center + a.support(-normal);
            Some(Gap {
                distance: normal.dot(deepest - b.center) - a.shape.rounding(),
                normal,
            })
        }
        (Some(_), None) => gap(b, a).map(|gap| Gap {
            distance: gap.distance,
            normal: -gap.normal,
        }),
        (None, None) => convex_gap(a, b),
    }
}

fn convex_gap(a: Piece<'_>, b: Piece<'_>) -> Option<Gap> {
    let offset = a.center - b.center;
    // Les deux formes sont convexes : `support` répond dans toute direction.
    a.shape.support(DVec3::X)?;
    b.shape.support(DVec3::X)?;
    // Support de la différence de Minkowski A - B.
    // Rotations en matrices : converties une fois, appliquées des dizaines de fois.
    let (turn_a, turn_b) = (DMat3::from_quat(a.rotation), DMat3::from_quat(b.rotation));
    let far = |shape: &dyn Shape, turn: &DMat3, direction: DVec3| {
        let local = DVec3::new(
            turn.x_axis.dot(direction),
            turn.y_axis.dot(direction),
            turn.z_axis.dot(direction),
        );
        *turn * shape.support(local).unwrap_or_default()
    };
    let support = |direction: DVec3| {
        offset + far(a.shape, &turn_a, direction) - far(b.shape, &turn_b, -direction)
    };
    let size = scale(a.size, b.size);
    let radii = a.shape.rounding() + b.shape.rounding();
    Some(match gjk(&support, offset, size) {
        Ok(closest) => Gap {
            distance: closest.length() - radii,
            normal: closest.try_normalize().unwrap_or(DVec3::Z),
        },
        Err(simplex) => {
            let (outward, depth) = epa(&support, simplex.points().to_vec(), size);
            Gap {
                distance: -depth - radii,
                normal: -outward,
            }
        }
    })
}

const ITERATIONS: usize = 128;

/// Un à quatre sommets de A - B, sans allocation : GJK en essaie jusqu'à quinze
/// sous-ensembles par itération, pour chaque paire de formes et chaque pas.
#[derive(Clone, Copy)]
struct Simplex {
    points: [DVec3; 4],
    count: usize,
}

impl Simplex {
    const EMPTY: Self = Self {
        points: [DVec3::ZERO; 4],
        count: 0,
    };

    fn push(&mut self, point: DVec3) {
        self.points[self.count] = point;
        self.count += 1;
    }

    fn points(&self) -> &[DVec3] {
        &self.points[..self.count]
    }
}

/// Gilbert-Johnson-Keerthi : point de A - B le plus proche de l'origine, ou le
/// simplexe qui la contient.
fn gjk(support: &impl Fn(DVec3) -> DVec3, offset: DVec3, size: f64) -> Result<DVec3, Simplex> {
    let mut closest = support(-offset.try_normalize().unwrap_or(DVec3::X));
    let mut simplex = Simplex::EMPTY;
    simplex.push(closest);
    for _ in 0..ITERATIONS {
        if closest.length() <= 1e-10 * size {
            return Err(simplex);
        }
        let next = support(-closest);
        let squared = closest.length_squared();
        if squared - closest.dot(next) <= 1e-12 * squared || simplex.points().contains(&next) {
            return Ok(closest);
        }
        simplex.push(next);
        let (nearer, kept) = nearest_on_simplex(&simplex);
        if kept.count == 4 {
            return Err(kept);
        }
        if nearer.length_squared() >= squared {
            return Ok(closest);
        }
        closest = nearer;
        simplex = kept;
    }
    Ok(closest)
}

/// Point du simplexe le plus proche de l'origine et sommets qui le portent.
/// Seuls les sous-ensembles qui contiennent le **dernier sommet ajouté** sont
/// essayés (7 au plus au lieu de 15) : les autres sont des parties du simplexe
/// précédent, dont le point le plus proche est déjà `closest` ; s'ils
/// l'emportaient, GJK ne progresserait plus et s'arrêterait sur `closest` de
/// toute façon (propriété du sous-algorithme de Johnson : Gilbert, Johnson et
/// Keerthi 1988). Mesuré le 19 décembre 2026 : sous-algorithme 34 % et GJK
/// 24 % plus rapides sur l'effondrement d'un mur de béton. Pas identique au bit
/// près : l'empreinte d'un tas du banc change à l'arrondi (scène chaotique), ses
/// grandeurs physiques non ; les autres empreintes du banc sont inchangées.
///
/// Tous les sous-ensembles partagent ce sommet : une seule matrice de Gram, des
/// arêtes qui en partent, sert à toutes les projections.
fn nearest_on_simplex(simplex: &Simplex) -> (DVec3, Simplex) {
    let others = simplex.count - 1;
    let newest = simplex.points[others];
    let mut edges = [DVec3::ZERO; 3];
    for (edge, &point) in edges.iter_mut().zip(&simplex.points[..others]) {
        *edge = point - newest;
    }
    let gram = edges.map(|row| edges.map(|column| row.dot(column)));
    let goal = edges.map(|edge| -edge.dot(newest));
    let mut best = (newest, newest.length_squared(), 0_usize);
    for mask in 1..(1_usize << others) {
        let Some(weights) = project_origin(&gram, &goal, mask) else {
            continue;
        };
        let point = newest + edges[0] * weights[0] + edges[1] * weights[1] + edges[2] * weights[2];
        let square = point.length_squared();
        if square < best.1 || (square == best.1 && mask.count_ones() < best.2.count_ones()) {
            best = (point, square, mask);
        }
    }
    let mut kept = Simplex::EMPTY;
    for (i, &point) in simplex.points[..others].iter().enumerate() {
        if best.2 & (1 << i) != 0 {
            kept.push(point);
        }
    }
    kept.push(newest);
    (best.0, kept)
}

/// Projection de l'origine sur l'enveloppe affine du dernier sommet et de ceux de
/// `mask` : poids de chaque arête, si elle tombe à l'intérieur du simplexe.
fn project_origin(gram: &[[f64; 3]; 3], goal: &[f64; 3], mask: usize) -> Option<[f64; 3]> {
    let mut chosen = [0; 3];
    let mut n = 0;
    for i in 0..3 {
        if mask & (1 << i) != 0 {
            chosen[n] = i;
            n += 1;
        }
    }
    let chosen = &chosen[..n];
    let largest = chosen.iter().map(|&i| gram[i][i]).fold(0.0, f64::max);
    // Élimination de Gauss ; la matrice de Gram est symétrique positive.
    let mut system = [[0.0_f64; 4]; 3];
    for (row, &i) in system.iter_mut().zip(chosen) {
        for (value, &j) in row.iter_mut().zip(chosen) {
            *value = gram[i][j];
        }
        row[3] = goal[i];
    }
    for pivot in 0..n {
        let above = system[pivot];
        if above[pivot] <= 1e-14 * largest {
            return None;
        }
        for row in &mut system[pivot + 1..n] {
            let factor = row[pivot] / above[pivot];
            for column in pivot + 1..n {
                row[column] -= factor * above[column];
            }
            row[3] -= factor * above[3];
        }
    }
    let mut weights = [0.0_f64; 3];
    let mut first = 1.0;
    for row in (0..n).rev() {
        let known: f64 = (row + 1..n)
            .map(|c| system[row][c] * weights[chosen[c]])
            .sum();
        let weight = (system[row][3] - known) / system[row][row];
        if weight < -1e-12 {
            return None;
        }
        weights[chosen[row]] = weight;
        first -= weight;
    }
    (first >= -1e-12).then_some(weights)
}

/// Face du polytope de EPA, sommets dans le sens direct vu de l'extérieur.
#[derive(Clone, Copy)]
struct Face {
    vertices: [usize; 3],
    normal: DVec3,
    distance: f64,
}

fn face(points: &[DVec3], vertices: [usize; 3]) -> Face {
    let [a, b, c] = vertices.map(|i| points[i]);
    match (b - a).cross(c - a).try_normalize() {
        Some(normal) => Face {
            vertices,
            normal,
            distance: normal.dot(a),
        },
        // Face aplatie : jamais choisie.
        None => Face {
            vertices,
            normal: DVec3::ZERO,
            distance: f64::INFINITY,
        },
    }
}

/// Complète le simplexe en tétraèdre. Échoue si A - B est plat, avec la normale
/// à cet ensemble : la pénétration des cœurs est alors nulle.
fn tetrahedron(
    support: &impl Fn(DVec3) -> DVec3,
    mut points: Vec<DVec3>,
    size: f64,
) -> Result<Vec<DVec3>, DVec3> {
    let tolerance = 1e-9 * size;
    let axes = [
        DVec3::X,
        -DVec3::X,
        DVec3::Y,
        -DVec3::Y,
        DVec3::Z,
        -DVec3::Z,
    ];
    while points.len() < 4 {
        let origin = points[0];
        let found = match points.len() {
            1 => axes
                .into_iter()
                .map(support)
                .find(|&w| (w - origin).length() > tolerance)
                .ok_or(-DVec3::Z),
            2 => {
                let line = (points[1] - origin).normalize_or_zero();
                let side = line.any_orthonormal_vector();
                let other = line.cross(side);
                [side, -side, other, -other]
                    .into_iter()
                    .map(support)
                    .find(|&w| (w - origin).cross(line).length() > tolerance)
                    .ok_or(side)
            }
            _ => {
                let normal = (points[1] - origin)
                    .cross(points[2] - origin)
                    .normalize_or_zero();
                [normal, -normal]
                    .into_iter()
                    .map(support)
                    .find(|&w| normal.dot(w - origin).abs() > tolerance)
                    .ok_or(normal)
            }
        };
        points.push(found?);
    }
    Ok(points)
}

/// Expanding Polytope Algorithm : direction sortante et profondeur du point du
/// bord de A - B le plus proche de l'origine, située à l'intérieur.
fn epa(support: &impl Fn(DVec3) -> DVec3, simplex: Vec<DVec3>, size: f64) -> (DVec3, f64) {
    let mut points = match tetrahedron(support, simplex, size) {
        Ok(points) => points,
        Err(flat) => return (flat, 0.0),
    };
    let center = points.iter().copied().sum::<DVec3>() / 4.0;
    let mut faces: Vec<Face> = [[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]]
        .into_iter()
        .map(|[a, b, c]| {
            let outward = face(&points, [a, b, c]);
            if outward.normal.dot(points[a] - center) < 0.0 {
                face(&points, [a, c, b])
            } else {
                outward
            }
        })
        .collect();

    let mut best = (DVec3::Z, 0.0);
    // Plus petite profondeur sûre : écarter d'autant sépare vraiment les formes.
    let mut safe = (DVec3::Z, f64::INFINITY);
    for _ in 0..ITERATIONS {
        let Some(nearest) = faces
            .iter()
            .filter(|f| f.distance.is_finite())
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
            .copied()
        else {
            break;
        };
        best = (nearest.normal, nearest.distance.max(0.0));
        let next = support(nearest.normal);
        let reach = nearest.normal.dot(next);
        if reach < safe.1 {
            safe = (nearest.normal, reach.max(0.0));
        }
        if nearest.normal.dot(next) - nearest.distance <= 1e-10 * size {
            break;
        }
        points.push(next);
        let added = points.len() - 1;

        // Retirer les faces visibles du nouveau point et refermer le trou.
        let mut horizon: Vec<(usize, usize)> = Vec::new();
        faces.retain(|f| {
            let visible = f.normal.dot(next - points[f.vertices[0]]) > 1e-12 * size;
            if visible {
                let [a, b, c] = f.vertices;
                for edge in [(a, b), (b, c), (c, a)] {
                    match horizon.iter().position(|&(x, y)| (y, x) == edge) {
                        Some(shared) => {
                            horizon.swap_remove(shared);
                        }
                        None => horizon.push(edge),
                    }
                }
            }
            !visible
        });
        if horizon.is_empty() {
            break;
        }
        for (a, b) in horizon {
            faces.push(face(&points, [a, b, added]));
        }
        // Un polyèdre fermé a au plus 2n - 4 faces (Euler). Au-delà, l'arrondi
        // entre faces presque coplanaires a mal refermé le trou : les faces en
        // double doubleraient à chaque tour, sans fin.
        if faces.len() > 2 * points.len() {
            return safe;
        }
    }
    best
}

/// Premier contact pendant que `a` parcourt `motion` par rapport à `b`.
///
/// Retourne la fraction du parcours, seulement si le rapprochement au contact,
/// rapporté au parcours **entier**, dépasse `slack` : c'est une **vitesse**, pas
/// la profondeur qui resterait après le contact. Un choc rapide atteint tard
/// dans le pas n'enfonce que peu, mais il n'est pas pour autant un appui : les
/// appuis ne voient que les écarts déjà petits au début du pas.
pub(crate) fn impact(a: Piece<'_>, b: Piece<'_>, motion: DVec3, slack: f64) -> Option<f64> {
    let (fraction, rate) = match (a.shape.sphere_radius(), b.shape.sphere_radius()) {
        (Some(radius_a), Some(radius_b)) => {
            spheres(a.center - b.center, radius_a + radius_b, motion)?
        }
        _ if a.shape.plane_normal().is_some() || b.shape.plane_normal().is_some() => {
            let gap = gap(a, b)?;
            let rate = -gap.normal.dot(motion);
            (rate > 0.0).then_some((gap.distance.max(0.0) / rate, rate))?
        }
        _ => advance(a, b, motion)?,
    };
    (fraction < 1.0 && rate > slack).then_some(fraction)
}

/// Deux sphères : `|d + u m| = R`, racine écrite pour éviter les annulations.
fn spheres(d: DVec3, radii: f64, motion: DVec3) -> Option<(f64, f64)> {
    let half_b = d.dot(motion);
    if half_b >= 0.0 {
        return None;
    }
    let distance = d.length();
    if distance <= radii {
        return Some((0.0, -half_b / distance.max(f64::MIN_POSITIVE)));
    }
    // b² - ac = a R² - |d × m|² (identité de Lagrange).
    let discriminant = motion.length_squared() * radii * radii - d.cross(motion).length_squared();
    if discriminant <= 0.0 {
        return None;
    }
    let root = discriminant.sqrt();
    let fraction = (distance - radii) * (distance + radii) / (-half_b + root);
    Some((fraction, root / radii))
}

/// Avancée conservative : sous une translation, la distance entre deux convexes
/// est une fonction convexe du chemin parcouru ; avancer de `distance / vitesse
/// de rapprochement` ne dépasse donc jamais le premier contact.
fn advance(a: Piece<'_>, b: Piece<'_>, motion: DVec3) -> Option<(f64, f64)> {
    let tolerance = 1e-9 * scale(a.size, b.size);
    let mut fraction = 0.0;
    let mut rate = 0.0;
    for _ in 0..64 {
        let moved = Piece {
            center: a.center + motion * fraction,
            ..a
        };
        let gap = gap(moved, b)?;
        rate = -gap.normal.dot(motion);
        if rate <= 0.0 {
            return None;
        }
        if gap.distance <= tolerance {
            break;
        }
        fraction += gap.distance / rate;
        if fraction >= 1.0 {
            return None;
        }
    }
    Some((fraction, rate))
}

/// Écart signé entre deux formes simples placées dans le monde (négatif en cas
/// de recouvrement) et normale unitaire de la seconde vers la première.
/// `None` pour deux plans ou un assemblage.
pub fn shape_gap(
    a: (&dyn Shape, DVec3, DQuat),
    b: (&dyn Shape, DVec3, DQuat),
) -> Option<(f64, DVec3)> {
    let piece = |(shape, center, rotation)| Piece {
        shape,
        center,
        rotation,
        size: extent(shape),
    };
    gap(piece(a), piece(b)).map(|gap| (gap.distance, gap.normal))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Capsule, ConvexHull, Cuboid, Cylinder, Sphere};

    /// Suite pseudo-aléatoire reproductible dans [-1, 1].
    fn noise() -> impl FnMut() -> f64 {
        let mut state = 0x2545_F491_4F6C_DD1D_u64;
        move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1_u64 << 52) as f64 - 1.0
        }
    }

    /// Un axe rond à peine enfoncé dans un morceau du bord de son trou, presque
    /// parfaitement aligné : les faces presque coplanaires ouvrent le polyèdre une fois sur
    /// cent, et sans garde-fou leur nombre double à chaque tour.
    #[test]
    fn an_axle_in_its_hole_does_not_run_away() {
        const SIDES: f64 = 8.0;
        let mut noise = noise();
        let step = std::f64::consts::TAU / SIDES;
        let ring =
            |i: f64, far: f64| DVec3::new(far * (i * step).cos(), 0.0, far * (i * step).sin());
        let axle = Cylinder::new(0.05, 0.04).unwrap();
        let mut tilt = [0.0; 3];
        for _ in 0..20_000 {
            let i = ((0.5 + 0.5 * noise()) * SIDES).floor();
            // Deux coins du trou, et un point dans la matière.
            let inner = 0.040_25 / (0.5 * step).cos();
            let points = [ring(i, inner), ring(i + 1.0, inner), ring(i + 0.5, 0.055)];
            let points = points.map(|p| [-0.045, 0.045].map(|y| p.with_y(y)));
            let hull = ConvexHull::new(points.concat()).unwrap();
            let depth = 6e-4 * noise().abs();
            let push = ring(i + noise().abs(), depth) + DVec3::Y * 5e-11 * noise();
            tilt.fill_with(|| 5e-12 * noise());
            let corner = Piece {
                rotation: DQuat::from_xyzw(tilt[0], tilt[1], tilt[2], 1.0),
                ..piece(&hull, hull.center_offset() - push)
            };
            let axle = Piece {
                rotation: DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2),
                ..piece(&axle, DVec3::ZERO)
            };
            let gap = gap(corner, axle).unwrap();
            // Reculer de cet écart le long de la normale sépare vraiment.
            assert!(gap.distance > -6e-4, "{}", gap.distance);
            let apart = along(corner, axle, gap.normal);
            assert!(
                (apart - gap.distance).abs() < 1e-6,
                "{apart} {}",
                gap.distance
            );
        }
    }

    fn piece(shape: &dyn Shape, center: DVec3) -> Piece<'_> {
        Piece {
            shape,
            center,
            rotation: DQuat::IDENTITY,
            size: extent(shape),
        }
    }

    /// Écart exact entre deux pavés alignés.
    fn boxes(offset: DVec3, half: DVec3) -> f64 {
        let beyond = offset.abs() - half;
        if beyond.max_element() > 0.0 {
            beyond.max(DVec3::ZERO).length()
        } else {
            beyond.max_element()
        }
    }

    #[test]
    fn boxes_match_the_exact_gap() {
        let mut random = noise();
        let mut vector = move || DVec3::new(random(), random(), random());
        for _ in 0..4_000 {
            let a = Cuboid::new(vector().abs() + DVec3::splat(0.1)).unwrap();
            let b = Cuboid::new(vector().abs() + DVec3::splat(0.1)).unwrap();
            let offset = vector() * 3.0;
            let half = a.support(DVec3::ONE).unwrap() + b.support(DVec3::ONE).unwrap();
            let found = gap(piece(&a, offset), piece(&b, DVec3::ZERO)).unwrap();
            let expected = boxes(offset, half);
            assert!(
                (found.distance - expected).abs() <= 1e-8,
                "{offset} {half} : {} au lieu de {expected}",
                found.distance
            );
        }
    }

    #[test]
    fn touching_boxes_have_the_face_normal() {
        let cube = Cuboid::new(DVec3::splat(0.5)).unwrap();
        for (offset, normal) in [
            (DVec3::new(0.0, 0.0, 1.0), DVec3::Z),
            (DVec3::new(0.25, -0.5, 1.0), DVec3::Z),
            (DVec3::new(-1.0, 0.25, 0.25), -DVec3::X),
        ] {
            let found = gap(piece(&cube, offset), piece(&cube, DVec3::ZERO)).unwrap();
            assert!(found.distance.abs() <= 1e-9, "{offset} {found:?}");
            assert!(
                (found.normal - normal).length() <= 1e-9,
                "{offset} {found:?}"
            );
        }
    }

    #[test]
    fn a_sphere_against_a_box_matches_the_exact_gap() {
        let mut random = noise();
        let mut vector = move || DVec3::new(random(), random(), random());
        let half = DVec3::new(0.5, 0.8, 0.3);
        let cube = Cuboid::new(half).unwrap();
        let ball = Sphere::new(0.2).unwrap();
        for _ in 0..4_000 {
            let center = vector() * 2.0;
            let found = gap(piece(&ball, center), piece(&cube, DVec3::ZERO)).unwrap();
            let expected = boxes(center, half) - 0.2;
            assert!(
                (found.distance - expected).abs() <= 1e-8,
                "{center} : {} au lieu de {expected}",
                found.distance
            );
        }
    }

    #[test]
    fn every_convex_pair_separates_along_its_normal() {
        // Propriété commune : déplacer `a` de `-distance` le long de la normale
        // amène les deux pièces exactement en contact.
        let shapes: [&dyn Shape; 5] = [
            &Sphere::new(0.4).unwrap(),
            &Cuboid::new(DVec3::new(0.3, 0.5, 0.4)).unwrap(),
            &Capsule::new(0.4, 0.2).unwrap(),
            &Cylinder::new(0.3, 0.4).unwrap(),
            &ConvexHull::new(vec![
                DVec3::new(0.5, 0.0, -0.2),
                DVec3::new(-0.3, 0.4, -0.2),
                DVec3::new(-0.3, -0.4, -0.2),
                DVec3::new(0.0, 0.0, 0.6),
            ])
            .unwrap(),
        ];
        let mut random = noise();
        let mut vector = move || DVec3::new(random(), random(), random());
        for a in shapes {
            for b in shapes {
                for _ in 0..40 {
                    let center = vector() * 1.2;
                    let first = gap(piece(a, center), piece(b, DVec3::ZERO)).unwrap();
                    // La séparation le long d'un axe ne dépasse jamais l'écart, et
                    // l'atteint sur la normale quand les pièces sont séparées.
                    let pair = (piece(a, center), piece(b, DVec3::ZERO));
                    let any = vector().try_normalize().unwrap_or(DVec3::X);
                    assert!(along(pair.0, pair.1, any) <= first.distance + 1e-9);
                    let best = along(pair.0, pair.1, first.normal);
                    assert!(first.distance <= 0.0 || (best - first.distance).abs() <= 1e-5);
                    let moved = center - first.normal * first.distance;
                    let second = gap(piece(a, moved), piece(b, DVec3::ZERO)).unwrap();
                    assert!(
                        second.distance.abs() <= 2e-3,
                        "{a:?} {b:?} {center} : {first:?} puis {second:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_first_contact_of_moving_boxes_is_found() {
        // Pavés de côté 1 : contact quand les centres sont à 1 l'un de l'autre.
        let cube = Cuboid::new(DVec3::splat(0.5)).unwrap();
        let a = piece(&cube, DVec3::new(-5.0, 0.2, 0.1));
        let b = piece(&cube, DVec3::ZERO);
        let fraction = impact(a, b, 100.0 * DVec3::X, 1e-9).unwrap();
        assert!((fraction - 0.04).abs() <= 1e-9, "{fraction}");
        assert_eq!(impact(a, b, -DVec3::X, 1e-9), None);
        let beside = piece(&cube, DVec3::new(-5.0, 1.001, 0.0));
        assert_eq!(impact(beside, b, 100.0 * DVec3::X, 1e-9), None);
    }

    /// Un choc rapide atteint à 90 % du parcours n'enfoncerait que de `0,1`,
    /// moins que `slack` : il reste un choc, car le rapprochement vaut `1`.
    #[test]
    fn a_fast_contact_late_in_the_motion_is_an_impact() {
        let cube = Cuboid::new(DVec3::splat(0.5)).unwrap();
        let a = piece(&cube, DVec3::new(-1.9, 0.0, 0.0));
        let b = piece(&cube, DVec3::ZERO);
        let fraction = impact(a, b, DVec3::X, 0.5).unwrap();
        assert!((fraction - 0.9).abs() <= 1e-9, "{fraction}");
        // Un rapprochement plus lent que `slack` n'est pas un choc.
        assert_eq!(impact(a, b, DVec3::X, 1.5), None);
    }
}
