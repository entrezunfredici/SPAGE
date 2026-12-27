//! Casse d'une pièce : méthode des coupes de la résistance des matériaux.
//! Voir `.agents/knowledge/physics/mechanics/structures.md`.
//!
//! Des plans de coupe perpendiculaires aux axes de la pièce sont préparés à sa
//! création. À chaque pas, ce qui agit d'un côté d'un plan (poids et inertie,
//! appuis, fixations) donne les efforts dans la section. Une [`Detail`] plus
//! fine ajoute des plans, préparés seulement pour les pièces sollicitées.

use engine_core::{ConvexHull, DMat3, DVec2, DVec3, Shape, convex_triangles};

use crate::{Effort, Strength, utilization};

/// Finesse avec laquelle les pièces se fendent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detail {
    /// Positions essayées par direction : au 1/`positions`, 2/`positions`…
    /// de la longueur.
    pub positions: u32,
    /// Plus mince morceau qu'une coupe peut produire, en m.
    pub thinnest: f64,
    /// Essayer aussi des plans à 45° entre deux axes de la pièce.
    pub oblique: bool,
}

impl Detail {
    /// Huit positions par axe, morceaux d'au moins 5 cm, pas de biais.
    pub const STANDARD: Self = Self {
        positions: 8,
        thinnest: 0.05,
        oblique: false,
    };
}

impl Default for Detail {
    fn default() -> Self {
        Self::STANDARD
    }
}

/// Taux atteint par une coupe ordinaire à partir duquel une pièce reçoit les
/// plans fins.
pub(crate) const STRESSED: f64 = 0.5;

/// Un morceau obtenu par une coupe, exprimé dans le repère de la pièce.
#[derive(Debug, Clone)]
pub(crate) struct Half {
    /// Sommets relatifs au centre du morceau.
    pub(crate) vertices: Vec<DVec3>,
    pub(crate) center: DVec3,
    /// Part du volume de la pièce.
    pub(crate) share: f64,
    /// Inertie par unité de masse autour du centre.
    pub(crate) inertia: DMat3,
}

/// Plan de coupe préparé : les points `p` tels que `normal · p = at`.
#[derive(Debug, Clone)]
pub(crate) struct Cut {
    /// Normale unité, dans le repère de la pièce.
    pub(crate) normal: DVec3,
    pub(crate) at: f64,
    /// Directions dans le plan.
    pub(crate) basis: [DVec3; 2],
    /// Centre de la section.
    pub(crate) middle: DVec3,
    /// Demi-largeurs d'un rectangle de même aire que la section, selon `basis`.
    pub(crate) half: [f64; 2],
    /// Côté sous le plan, puis au-delà.
    pub(crate) sides: [Half; 2],
}

/// Action répartie sur une partie de la pièce, dans son repère.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Spread {
    pub(crate) force: DVec3,
    /// Couple libre, en plus de la force appliquée en `point`.
    pub(crate) couple: DVec3,
    pub(crate) point: DVec3,
    /// Étendue sur laquelle l'action est répartie.
    pub(crate) low: DVec3,
    pub(crate) high: DVec3,
    /// Appui continu sur le sol rigide.
    pub(crate) foundation: bool,
}

/// Mouvement de la pièce, dans son repère, pour les forces réparties.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Motion {
    /// `g - a` au centre de la pièce.
    pub(crate) field: DVec3,
    pub(crate) angular: DVec3,
    pub(crate) spin: DVec3,
}

/// Enveloppe convexe de points d'un plan, dans le sens direct.
pub(crate) fn hull(points: &[DVec2]) -> Vec<DVec2> {
    // Chaîne monotone.
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    sorted.dedup_by(|a, b| a.distance_squared(*b) < 1e-18);
    if sorted.len() < 3 {
        return sorted;
    }
    let mut hull: Vec<DVec2> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        for step in 0..sorted.len() {
            let next = sorted[if pass == 0 {
                step
            } else {
                sorted.len() - 1 - step
            }];
            while hull.len() >= start + 2 {
                let (a, b) = (hull[hull.len() - 2], hull[hull.len() - 1]);
                if (b - a).perp_dot(next - a) > 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(next);
        }
        hull.pop();
    }
    hull
}

/// Aire de l'enveloppe convexe de points d'un plan.
pub(crate) fn area(points: &[DVec2]) -> f64 {
    let hull = hull(points);
    (1..hull.len().saturating_sub(1))
        .map(|i| 0.5 * (hull[i] - hull[0]).perp_dot(hull[i + 1] - hull[0]))
        .sum::<f64>()
        .abs()
}

/// Seuls les vrais sommets : sans les points sur une face ou une arête, qui
/// s'accumuleraient de casse en casse. Un vrai sommet touche au moins trois
/// faces de directions indépendantes.
pub(crate) fn corners(points: &[DVec3]) -> Vec<DVec3> {
    let size = points.iter().map(|p| p.length()).fold(1e-3, f64::max);
    let faces: Vec<(DVec3, f64)> = convex_triangles(points)
        .into_iter()
        .filter_map(|[a, b, c]| {
            // Un triangle presque aplati aurait une normale sans signification.
            let cross = (b - a).cross(c - a);
            let normal = (cross.length() > 1e-9 * size * size).then(|| cross.normalize())?;
            Some((normal, normal.dot(a)))
        })
        .collect();
    let mut found: Vec<DVec3> = Vec::new();
    for &point in points {
        let mut normals: Vec<DVec3> = Vec::new();
        for &(normal, height) in &faces {
            if (normal.dot(point) - height).abs() <= 1e-9 * size
                && !normals.iter().any(|n| n.dot(normal) > 1.0 - 1e-9)
            {
                normals.push(normal);
            }
        }
        let corner = normals.len() >= 3;
        if corner && !found.iter().any(|q| q.distance_squared(point) < 1e-18) {
            found.push(point);
        }
    }
    found
}

fn half(points: Vec<DVec3>) -> Option<(ConvexHull, Vec<DVec3>)> {
    let vertices = corners(&points);
    let hull = ConvexHull::new(vertices.clone()).ok()?;
    hull.mass_properties()?;
    let shift = hull.center_offset();
    Some((hull, vertices.into_iter().map(|v| v - shift).collect()))
}

/// Normales des plans, avec leurs deux directions. Les axes d'abord ; puis,
/// avec `oblique`, les six diagonales entre deux axes.
///
/// Un cristal à clivage parfait ne se fend que sur ses plans de `cleavage`.
fn directions(oblique: bool, cleavage: &[DVec3]) -> Vec<(DVec3, [DVec3; 2])> {
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    if !cleavage.is_empty() {
        return cleavage
            .iter()
            .map(|&normal| match axes.iter().position(|&a| a == normal) {
                Some(k) => (normal, [axes[(k + 1) % 3], axes[(k + 2) % 3]]),
                None => {
                    let first = normal.any_orthonormal_vector();
                    (normal, [first, normal.cross(first)])
                }
            })
            .collect();
    }
    let mut found: Vec<(DVec3, [DVec3; 2])> = (0..3)
        .map(|k| (axes[k], [axes[(k + 1) % 3], axes[(k + 2) % 3]]))
        .collect();
    if oblique {
        for k in 0..3 {
            let (first, second) = (axes[(k + 1) % 3], axes[(k + 2) % 3]);
            for sign in [1.0, -1.0] {
                let normal = (first + second * sign).normalize();
                found.push((normal, [axes[k], normal.cross(axes[k])]));
            }
        }
    }
    found
}

type Edges = Vec<(DVec3, DVec3)>;

/// Arêtes du maillage de la surface : la section passe par elles.
fn edges(vertices: &[DVec3]) -> Edges {
    let mut edges = Edges::new();
    for [a, b, c] in convex_triangles(vertices) {
        for edge in [(a, b), (b, c), (c, a)] {
            if !edges
                .iter()
                .any(|&(x, y)| (x == edge.0 && y == edge.1) || (x == edge.1 && y == edge.0))
            {
                edges.push(edge);
            }
        }
    }
    edges
}

/// Coupe d'un polyèdre convexe par un plan ; `None` s'il ne le partage pas.
pub(crate) fn cut_at(vertices: &[DVec3], normal: DVec3, basis: [DVec3; 2], at: f64) -> Option<Cut> {
    let volume = ConvexHull::new(vertices.to_vec()).ok()?.volume()?;
    plane(vertices, &edges(vertices), volume, (normal, basis), at)
}

fn plane(
    vertices: &[DVec3],
    edges: &[(DVec3, DVec3)],
    volume: f64,
    (normal, basis): (DVec3, [DVec3; 2]),
    at: f64,
) -> Option<Cut> {
    let section: Vec<DVec3> = edges
        .iter()
        .filter_map(|&(a, b)| {
            let (from, to) = (a.dot(normal), b.dot(normal));
            ((from - at) * (to - at) <= 0.0 && from != to)
                .then(|| a + (b - a) * ((at - from) / (to - from)))
        })
        .collect();
    if section.len() < 3 {
        return None;
    }
    let range = |axis: DVec3| {
        section
            .iter()
            .map(|p| p.dot(axis))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
                (a.min(x), b.max(x))
            })
    };
    let [u, v] = basis;
    let ((u0, u1), (v0, v1)) = (range(u), range(v));
    let flat: Vec<DVec2> = section
        .iter()
        .map(|p| DVec2::new(p.dot(u), p.dot(v)))
        .collect();
    let (width, height) = (u1 - u0, v1 - v0);
    if width <= 0.0 || height <= 0.0 {
        return None;
    }
    let fill = (area(&flat) / (width * height)).clamp(0.0, 1.0).sqrt();
    let middle = normal * at + u * (0.5 * (u0 + u1)) + v * (0.5 * (v0 + v1));

    let side = |keep: &dyn Fn(f64) -> bool| -> Option<Half> {
        let mut points: Vec<DVec3> = vertices
            .iter()
            .copied()
            .filter(|p| keep(p.dot(normal)))
            .collect();
        for &p in &section {
            if !points.iter().any(|q| q.distance_squared(p) < 1e-18) {
                points.push(p);
            }
        }
        let (hull, local) = half(points)?;
        let solid = hull.mass_properties()?;
        Some(Half {
            vertices: local,
            center: hull.center_offset(),
            share: solid.volume / volume,
            inertia: solid.inertia,
        })
    };
    let (Some(below), Some(above)) = (side(&|x| x < at), side(&|x| x > at)) else {
        return None;
    };
    Some(Cut {
        normal,
        at,
        basis,
        middle,
        half: [0.5 * width * fill, 0.5 * height * fill],
        sides: [below, above],
    })
}

/// Plans de coupe d'un polyèdre convexe donné par ses sommets, relatifs à son
/// centre de masse. `cleavage` : voir [`crate::Material::cleavage`].
pub(crate) fn cuts(vertices: &[DVec3], detail: Detail, cleavage: &[DVec3]) -> Vec<Cut> {
    if vertices.len() < 4 {
        return Vec::new();
    }
    let Some(volume) = ConvexHull::new(vertices.to_vec())
        .ok()
        .and_then(|hull| hull.volume())
    else {
        return Vec::new();
    };
    let edges = edges(vertices);

    // Un plan en biais près d'un coin ne détache qu'un éclat : les morceaux
    // fins doivent aussi avoir le volume d'un cube de côté `thinnest`.
    let smallest = if detail == Detail::STANDARD && cleavage.is_empty() {
        0.0
    } else {
        detail.thinnest.powi(3) / volume
    };
    let thinnest = detail.thinnest;
    let mut found = Vec::new();
    for (normal, basis) in directions(detail.oblique, cleavage) {
        let heights = vertices.iter().map(|v| v.dot(normal));
        let low = heights.clone().fold(f64::INFINITY, f64::min);
        let high = heights.fold(f64::NEG_INFINITY, f64::max);
        for step in 1..detail.positions {
            let at = low + (high - low) * f64::from(step) / f64::from(detail.positions);
            if at - low < thinnest - 1e-9 || high - at < thinnest - 1e-9 {
                continue;
            }
            let Some(cut) = plane(vertices, &edges, volume, (normal, basis), at) else {
                continue;
            };
            if cut.sides.iter().any(|side| side.share < smallest) {
                continue;
            }
            found.push(cut);
        }
    }
    found
}

/// Nombre d'éclats d'une pièce qui éclate : compromis de coût, un vrai verre
/// trempé en donne des milliers.
const SHARDS: usize = 32;
/// Plus mince éclat, en m.
const SHARD: f64 = 0.02;

/// Partage encore les morceaux, toujours le plus gros en travers de sa plus
/// grande longueur, jusqu'à [`SHARDS`] éclats.
pub(crate) fn shatter(halves: &[Half]) -> Vec<Half> {
    let middle = Detail {
        positions: 2,
        thinnest: SHARD,
        oblique: false,
    };
    let mut open = halves.to_vec();
    let mut done = Vec::new();
    while open.len() + done.len() < SHARDS {
        let Some(index) = (0..open.len()).max_by(|&a, &b| open[a].share.total_cmp(&open[b].share))
        else {
            break;
        };
        let whole = open.swap_remove(index);
        let length = |normal: DVec3| {
            let heights = whole.vertices.iter().map(|v| v.dot(normal));
            heights.clone().fold(f64::NEG_INFINITY, f64::max)
                - heights.fold(f64::INFINITY, f64::min)
        };
        let best = cuts(&whole.vertices, middle, &[])
            .into_iter()
            .max_by(|a, b| length(a.normal).total_cmp(&length(b.normal)));
        match best {
            Some(cut) => open.extend(cut.sides.map(|side| Half {
                center: whole.center + side.center,
                share: whole.share * side.share,
                ..side
            })),
            None => done.push(whole),
        }
    }
    done.extend(open);
    done
}

/// Étendue d'une boîte le long de `normal`.
pub(crate) fn along(normal: DVec3, low: DVec3, high: DVec3) -> (f64, f64) {
    let (a, b) = (normal * low, normal * high);
    (a.min(b).element_sum(), a.max(b).element_sum())
}

/// `point` ramené à la hauteur `height` le long de `normal`.
fn raised(point: DVec3, normal: DVec3, height: f64) -> DVec3 {
    // Le long d'un axe, la coordonnée est posée sans erreur d'arrondi.
    match (0..3).find(|&k| normal[k] == 1.0) {
        Some(axis) => {
            let mut moved = point;
            moved[axis] = height;
            moved
        }
        None => point + normal * (height - normal.dot(point)),
    }
}

/// Vrai pour une section posée à plat de part et d'autre sur un sol rigide : elle
/// ne peut ni fléchir ni être cisaillée, le sol réagit là où la charge pousse.
pub(crate) fn carried(cut: &Cut, actions: &[Spread]) -> bool {
    actions.iter().any(|a| {
        let (low, high) = along(cut.normal, a.low, a.high);
        a.foundation && low < cut.at - 1e-3 && high > cut.at + 1e-3
    })
}

/// Efforts dans la section d'une coupe : résultante de ce qui agit au-delà du
/// plan, dans la base `(normal, basis)`.
pub(crate) fn section(cut: &Cut, mass: f64, motion: &Motion, actions: &[Spread]) -> Effort {
    let normal = cut.normal;
    let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
    for action in actions {
        let (low, high) = along(normal, action.low, action.high);
        let (share, point) = if high - low > 1e-6 {
            let share = ((high - cut.at) / (high - low)).clamp(0.0, 1.0);
            let point = if share < 1.0 {
                raised(action.point, normal, 0.5 * (cut.at.max(low) + high))
            } else {
                action.point
            };
            (share, point)
        } else {
            (
                f64::from(u8::from(action.point.dot(normal) > cut.at)),
                action.point,
            )
        };
        if share == 0.0 {
            continue;
        }
        force += action.force * share;
        moment += (point - cut.middle).cross(action.force * share) + action.couple * share;
    }

    // Poids et inertie du morceau : le champ `g - a` varie linéairement.
    let part = &cut.sides[1];
    let own_mass = mass * part.share;
    let at = part.center;
    let field = motion.field - motion.angular.cross(at) - motion.spin.cross(motion.spin.cross(at));
    let body = field * own_mass;
    let tensor = part.inertia * own_mass;
    force += body;
    moment += (at - cut.middle).cross(body)
        - (tensor * motion.angular + motion.spin.cross(tensor * motion.spin));

    let [u, v] = cut.basis;
    let tension = force.dot(normal);
    let hold = if carried(cut, actions) { 0.0 } else { 1.0 };
    Effort {
        normal: tension,
        shear: hold * (force - normal * tension).length(),
        bending: [hold * moment.dot(u), hold * moment.dot(v)],
        torsion: hold * moment.dot(normal),
        force,
        moment,
    }
}

/// Taux de travail à atteindre pour que la fissure puisse **aussi** payer sa
/// surface ; jamais sous 1.
///
/// L'énergie élastique d'une pièce en flexion, `σ² V / (6 E)`, doit atteindre
/// `G A`, avec `G = K² / E`. Pour `σ = u f_t`, cela donne `u² ≥ 6 l A / V`, où
/// `l = (K / f_t)²` : la raideur `E` disparaît.
/// `volume / aire` est la longueur de la pièce en travers de la coupe : plus
/// elle est courte, plus il faut forcer.
pub(crate) fn energy_threshold(half: [f64; 2], volume: f64, length: f64) -> f64 {
    let area = 4.0 * half[0] * half[1];
    (6.0 * length * area / volume).sqrt().max(1.0)
}

/// Taux de chaque coupe : au-delà de 1, la résistance est dépassée **et**
/// l'énergie suffit.
pub(crate) fn ratios(
    cuts: &[Cut],
    mass: f64,
    motion: &Motion,
    actions: &[Spread],
    strength: &Strength,
    (volume, length): (f64, f64),
) -> Vec<f64> {
    cuts.iter()
        .map(|cut| {
            let effort = section(cut, mass, motion, actions);
            let stress = utilization(&effort, cut.half, strength);
            stress / energy_threshold(cut.half, volume, length)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f64 = engine_core::EARTH_GRAVITY;

    fn block(half: DVec3) -> Vec<DVec3> {
        (0..8)
            .map(|i| {
                let sign = |bit: u8| if i & bit == 0 { -1.0 } else { 1.0 };
                half * DVec3::new(sign(1), sign(2), sign(4))
            })
            .collect()
    }

    #[test]
    fn cuts_of_a_beam_split_its_volume() {
        // Poutre de 1,6 × 0,2 × 0,1 m.
        let cuts = cuts(&block(DVec3::new(0.8, 0.1, 0.05)), Detail::STANDARD, &[]);
        let along: Vec<&Cut> = cuts.iter().filter(|c| c.normal == DVec3::X).collect();
        assert_eq!(along.len(), 7);
        for cut in along {
            let [below, above] = &cut.sides;
            assert!((below.share + above.share - 1.0).abs() <= 1e-9);
            assert!((above.share - (0.8 - cut.at) / 1.6).abs() <= 1e-9);
            assert!((cut.half[0] - 0.1).abs() <= 1e-9 && (cut.half[1] - 0.05).abs() <= 1e-9);
        }
        // Les morceaux d'un pavé restent des pavés à huit sommets.
        for c in &cuts {
            for s in &c.sides {
                assert_eq!(
                    s.vertices.len(),
                    8,
                    "{} {} {:?}",
                    c.normal,
                    c.at,
                    s.vertices
                );
            }
        }
        // 10 cm d'épaisseur : une seule coupe laisse au moins 5 cm de chaque côté.
        assert_eq!(cuts.iter().filter(|c| c.normal == DVec3::Z).count(), 1);
    }

    #[test]
    fn a_shorter_piece_needs_more_stress_to_crack() {
        // Pavés de section 0,2 × 0,1 m, coupés au milieu de leur longueur ;
        // longueur caractéristique 0,1 m : seuil √(0,6 / L), au moins 1.
        for (length, expected) in [(2.4, 1.0), (0.6, 1.0), (0.3, 2.0_f64.sqrt()), (0.15, 2.0)] {
            let cuts = cuts(
                &block(DVec3::new(length / 2.0, 0.1, 0.05)),
                Detail::STANDARD,
                &[],
            );
            let middle = cuts
                .iter()
                .find(|c| c.normal == DVec3::X && c.at.abs() <= 1e-9)
                .unwrap();
            let found = energy_threshold(middle.half, length * 0.02, 0.1);
            assert!((found - expected).abs() <= 1e-9, "{length} : {found}");
        }
    }

    #[test]
    fn a_cantilever_under_its_own_weight_matches_statics() {
        // Encastrée en x = -0,8 : à la section x, M = ρ A g (0,8 - x)² / 2.
        let (mass, length) = (80.0, 1.6);
        let cuts = cuts(&block(DVec3::new(0.8, 0.1, 0.05)), Detail::STANDARD, &[]);
        let motion = Motion {
            field: DVec3::new(0.0, 0.0, -G),
            angular: DVec3::ZERO,
            spin: DVec3::ZERO,
        };
        for cut in cuts.iter().filter(|c| c.normal == DVec3::X) {
            let effort = section(cut, mass, &motion, &[]);
            let beyond = 0.8 - cut.at;
            let weight = mass * G * beyond / length;
            assert!((effort.shear - weight).abs() <= 1e-9);
            let bending = effort.bending[0].hypot(effort.bending[1]);
            assert!((bending - weight * beyond / 2.0).abs() <= 1e-9, "{bending}");
            assert!(effort.normal.abs() <= 1e-9);
        }
    }

    const FINE: Detail = Detail {
        positions: 16,
        thinnest: 0.02,
        oblique: true,
    };

    #[test]
    fn fine_cuts_add_slanted_planes_that_split_the_volume() {
        // Cube de 20 cm.
        let found = cuts(&block(DVec3::splat(0.1)), FINE, &[]);
        let slanted: Vec<&Cut> = found
            .iter()
            .filter(|c| c.normal.abs().max_element() < 0.9)
            .collect();
        assert!(!slanted.is_empty());
        for cut in &found {
            let [below, above] = &cut.sides;
            assert!((below.share + above.share - 1.0).abs() <= 1e-9);
            // Aucun éclat plus petit qu'un cube de 2 cm.
            assert!(below.share.min(above.share) >= 0.001 - 1e-12);
        }
        // À 45° par le centre : un rectangle de 20 × 20√2 cm.
        let diagonal = slanted.iter().find(|c| c.at.abs() <= 1e-9).unwrap();
        let area = 4.0 * diagonal.half[0] * diagonal.half[1];
        assert!((area - 0.04 * 2.0_f64.sqrt()).abs() <= 1e-9, "{area}");
        assert!(cuts(&block(DVec3::splat(0.1)), Detail::STANDARD, &[]).len() < found.len());
    }

    #[test]
    fn a_cleavage_plane_feels_the_normal_stress_of_statics() {
        // Barreau tiré selon x par 1 MPa : sur un plan de normale n, la
        // contrainte normale est σ cos²θ (loi de Sohncke), le cisaillement
        // moyen σ sinθ cosθ.
        let (area, stress) = (0.2 * 0.1, 1e6);
        let end = |x: f64, force: f64| Spread {
            force: DVec3::X * force,
            couple: DVec3::ZERO,
            point: DVec3::X * x,
            low: DVec3::X * x,
            high: DVec3::X * x,
            foundation: false,
        };
        let pull = [end(-0.8, -stress * area), end(0.8, stress * area)];
        let still = Motion {
            field: DVec3::ZERO,
            angular: DVec3::ZERO,
            spin: DVec3::ZERO,
        };
        for name in ["DIAMANT", "CALCITE"] {
            let planes = crate::Material::named(name).unwrap().cleavage();
            let found = cuts(
                &block(DVec3::new(0.8, 0.1, 0.05)),
                Detail::STANDARD,
                &planes,
            );
            let mut checked = 0;
            for cut in &found {
                assert!(planes.contains(&cut.normal));
                let [below, above] = &cut.sides;
                assert!((below.share + above.share - 1.0).abs() <= 1e-9);
                let section_area = 4.0 * cut.half[0] * cut.half[1];
                let cos = cut.normal.x.abs();
                // Seulement les plans qui traversent tout le barreau.
                if (section_area - area / cos).abs() > 1e-9 {
                    continue;
                }
                let effort = section(cut, 1.0, &still, &pull);
                let normal = effort.normal / section_area;
                assert!((normal / (stress * cos * cos) - 1.0).abs() <= 1e-9);
                let shear = effort.shear / section_area;
                let sin = (1.0 - cos * cos).sqrt();
                assert!((shear - stress * sin * cos).abs() <= 1e-3);
                checked += 1;
            }
            assert!(checked >= 3, "{name} : {checked}");
        }
    }

    #[test]
    fn shards_share_the_whole_volume_and_mass_center() {
        let half = DVec3::new(0.9, 0.2, 0.05);
        let start = cuts(&block(half), Detail::STANDARD, &[]).remove(0);
        let shards = shatter(&start.sides);
        assert_eq!(shards.len(), SHARDS);
        let total: f64 = shards.iter().map(|s| s.share).sum();
        assert!((total - 1.0).abs() <= 1e-9);
        let center: DVec3 = shards.iter().map(|s| s.center * s.share).sum();
        assert!(center.length() <= 1e-9, "{center}");
        for shard in &shards {
            for vertex in &shard.vertices {
                let at = (shard.center + *vertex).abs();
                assert!((at - half).max_element() <= 1e-9);
            }
        }
        // Trop petit pour être partagé : rien de plus.
        let small = cuts(
            &block(DVec3::splat(0.02)),
            Detail {
                positions: 2,
                thinnest: SHARD,
                oblique: false,
            },
            &[],
        )
        .remove(0);
        assert!(shatter(&small.sides).len() <= 8);
    }

    #[test]
    fn a_slanted_section_carries_the_weight_beyond_it() {
        // Poutre en porte-à-faux : sur un plan en biais, l'effort dans la
        // section est le poids du morceau au-delà, réparti entre traction et
        // cisaillement.
        let mass = 80.0;
        let found = cuts(&block(DVec3::new(0.8, 0.1, 0.05)), FINE, &[]);
        let motion = Motion {
            field: DVec3::new(0.0, 0.0, -G),
            angular: DVec3::ZERO,
            spin: DVec3::ZERO,
        };
        let mut checked = 0;
        for cut in found.iter().filter(|c| c.normal.abs().max_element() < 0.9) {
            let effort = section(cut, mass, &motion, &[]);
            let weight = mass * G * cut.sides[1].share;
            assert!((effort.force.length() - weight).abs() <= 1e-9);
            assert!((effort.normal.hypot(effort.shear) - weight).abs() <= 1e-9);
            checked += 1;
        }
        assert!(checked > 10, "{checked}");
    }
}
