//! Points de contact entre deux pièces, nécessaires à la rotation.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use glam::{DVec2, DVec3};

use crate::geometry::{Gap, Piece};
use crate::mass::convex_polygon;

#[derive(Debug, Clone, Copy)]
pub(crate) struct ContactPoint {
    /// Point du monde, à mi-chemin entre les deux surfaces.
    pub(crate) position: DVec3,
    /// Écart signé en ce point, le long de la normale.
    pub(crate) gap: f64,
}

pub(crate) struct Manifold {
    /// Normale unitaire de `b` vers `a`.
    pub(crate) normal: DVec3,
    pub(crate) points: Vec<ContactPoint>,
}

/// Face, arête ou sommet de la surface qui avance le plus vers `direction`.
fn feature(piece: Piece<'_>, direction: DVec3) -> Vec<DVec3> {
    let local = piece.rotation.inverse() * direction;
    let rounding = direction * piece.shape.rounding();
    let mut points: Vec<DVec3> = piece
        .shape
        .feature(local)
        .into_iter()
        .map(|point| piece.center + piece.rotation * point + rounding)
        .collect();
    if points.is_empty() {
        points.push(piece.center + piece.support(direction) + rounding);
    }
    points
}

/// Points les plus proches de deux segments non parallèles.
fn segments(a: [DVec3; 2], b: [DVec3; 2]) -> Option<(DVec3, DVec3)> {
    let (da, db, offset) = (a[1] - a[0], b[1] - b[0], a[0] - b[0]);
    let (aa, bb, ab) = (da.length_squared(), db.length_squared(), da.dot(db));
    let determinant = aa * bb - ab * ab;
    if determinant <= 1e-6 * aa * bb {
        return None;
    }
    let s = ((ab * db.dot(offset) - bb * da.dot(offset)) / determinant).clamp(0.0, 1.0);
    let t = ((ab * s + db.dot(offset)) / bb).clamp(0.0, 1.0);
    let s = ((ab * t - da.dot(offset)) / aa).clamp(0.0, 1.0);
    Some((a[0] + da * s, b[0] + db * t))
}

/// Garde la partie de `shape` située du bon côté de la droite.
fn clip(shape: &[(DVec2, DVec3)], origin: DVec2, inward: DVec2) -> Vec<(DVec2, DVec3)> {
    let side = |p: DVec2| (p - origin).dot(inward);
    let mut kept = Vec::new();
    // Un segment n'est pas refermé sur lui-même.
    let edges = if shape.len() > 2 {
        shape.len()
    } else {
        shape.len().saturating_sub(1)
    };
    for (index, &(p, world)) in shape.iter().enumerate() {
        if side(p) >= 0.0 {
            kept.push((p, world));
        }
        if index < edges {
            let (q, next) = shape[(index + 1) % shape.len()];
            let (from, to) = (side(p), side(q));
            if (from < 0.0) != (to < 0.0) && from != to {
                let t = from / (from - to);
                kept.push((p + (q - p) * t, world + (next - world) * t));
            }
        }
    }
    kept
}

/// Recouvrement des deux contours, vu le long de la normale.
fn overlap_points(reference: &[DVec3], incident: &[DVec3], normal: DVec3) -> Vec<DVec3> {
    let (u, v) = normal.any_orthonormal_pair();
    let flat = |p: DVec3| DVec2::new(p.dot(u), p.dot(v));
    let ordered = |points: &[DVec3]| -> Vec<(DVec2, DVec3)> {
        let projected: Vec<DVec2> = points.iter().map(|&p| flat(p)).collect();
        if points.len() < 3 {
            projected.into_iter().zip(points.iter().copied()).collect()
        } else {
            convex_polygon(&projected)
                .into_iter()
                .map(|i| (projected[i], points[i]))
                .collect()
        }
    };
    let border = ordered(reference);
    let mut shape = ordered(incident);
    if border.len() >= 3 {
        for (index, &(from, _)) in border.iter().enumerate() {
            let (to, _) = border[(index + 1) % border.len()];
            let edge = to - from;
            // Contour direct : l'intérieur est à gauche de chaque arête.
            shape = clip(&shape, from, DVec2::new(-edge.y, edge.x));
        }
    } else if border.len() == 2 {
        // Deux arêtes parallèles : garder la partie commune.
        let (from, to) = (border[0].0, border[1].0);
        shape = clip(&shape, from, to - from);
        shape = clip(&shape, to, from - to);
    }
    shape.into_iter().map(|(_, world)| world).collect()
}

/// Normale du plan moyen d'une face, orientée comme `towards`.
fn face_normal(face: &[DVec3], towards: DVec3) -> DVec3 {
    if face.len() < 3 {
        return towards;
    }
    let center = face.iter().copied().sum::<DVec3>() / face.len() as f64;
    let mut best = DVec3::ZERO;
    for (index, &first) in face.iter().enumerate() {
        for &second in &face[index + 1..] {
            let cross = (first - center).cross(second - center);
            if cross.length_squared() > best.length_squared() {
                best = cross;
            }
        }
    }
    let normal = best.try_normalize().unwrap_or(towards);
    if normal.dot(towards) < 0.0 {
        -normal
    } else {
        normal
    }
}

/// Ramène les points d'une face contre une face à quatre au plus, sans
/// doublons.
///
/// Le découpage de deux contours presque confondus (écart de l'ordre de `1e-10`
/// entre les arêtes) ajoute des points parasites : sommets en double, points au
/// milieu d'une arête. Leur nombre changeait d'un pas à l'autre, et le démarrage
/// à chaud d'un appui, qui associe chaque point à celui du pas précédent, partait
/// de valeurs fausses. On garde le point le plus enfoncé, le plus éloigné de lui,
/// puis le plus éloigné de leur droite de chaque côté (aire maximale).
fn reduce(mut points: Vec<ContactPoint>, normal: DVec3) -> Vec<ContactPoint> {
    let diameter = points
        .iter()
        .flat_map(|p| {
            points
                .iter()
                .map(move |q| (p.position - q.position).length())
        })
        .fold(0.0, f64::max);
    let mut merged: Vec<ContactPoint> = Vec::with_capacity(points.len());
    for point in points.drain(..) {
        match merged
            .iter_mut()
            .find(|kept| (kept.position - point.position).length() <= 1e-3 * diameter)
        {
            Some(kept) if point.gap < kept.gap => *kept = point,
            Some(_) => {}
            None => merged.push(point),
        }
    }
    if merged.len() <= 4 {
        return merged;
    }

    let deepest = (0..merged.len())
        .min_by(|&i, &j| merged[i].gap.total_cmp(&merged[j].gap))
        .unwrap_or(0);
    let from = merged[deepest].position;
    let far = (0..merged.len())
        .filter(|&i| i != deepest)
        .max_by(|&i, &j| {
            let (di, dj) = (merged[i].position - from, merged[j].position - from);
            di.length_squared().total_cmp(&dj.length_squared())
        })
        .unwrap_or(0);
    let axis = merged[far].position - from;
    // Aire signée du triangle (deepest, far, i) vue le long de la normale.
    let area = |i: usize| axis.cross(merged[i].position - from).dot(normal);
    let rest = || (0..merged.len()).filter(|&i| i != deepest && i != far);
    let left = rest().max_by(|&i, &j| area(i).total_cmp(&area(j)));
    let right = rest().min_by(|&i, &j| area(i).total_cmp(&area(j)));
    let mut kept = vec![deepest, far];
    for index in left.into_iter().chain(right) {
        if !kept.contains(&index) {
            kept.push(index);
        }
    }
    kept.sort_unstable();
    kept.into_iter().map(|i| merged[i]).collect()
}

/// `None` si les pièces sont plus éloignées que `margin`, ou sont deux plans.
/// `gap` est l'écart entre ces deux pièces ([`crate::geometry::gap`]).
pub(crate) fn manifold(gap: Gap, a: Piece<'_>, b: Piece<'_>, margin: f64) -> Option<Manifold> {
    if gap.distance > margin {
        return None;
    }
    let normal = gap.normal;
    // `surface` est sur `a` quand `side` vaut -1, sur `b` quand il vaut +1.
    let between = |surface: DVec3, distance: f64, side: f64| ContactPoint {
        position: surface + normal * (0.5 * distance * side),
        gap: distance,
    };

    let mut points = Vec::new();
    if let Some(plane) = b.plane_normal() {
        for point in feature(a, -normal) {
            let distance = plane.dot(point - b.center);
            if distance <= margin.max(gap.distance) {
                points.push(between(point, distance, -1.0));
            }
        }
    } else if let Some(plane) = a.plane_normal() {
        for point in feature(b, normal) {
            let distance = plane.dot(point - a.center);
            if distance <= margin.max(gap.distance) {
                points.push(between(point, distance, 1.0));
            }
        }
    } else {
        let (on_a, on_b) = (feature(a, -normal), feature(b, normal));
        if on_a.len() == 1 {
            points.push(between(on_a[0], gap.distance, -1.0));
        } else if on_b.len() == 1 {
            points.push(between(on_b[0], gap.distance, 1.0));
        } else if on_a.len() == 2
            && on_b.len() == 2
            && let Some((p, q)) = segments([on_a[0], on_a[1]], [on_b[0], on_b[1]])
        {
            points.push(between(p, normal.dot(p - q), -1.0));
        } else {
            // La face la plus riche sert de référence, l'autre est découpée.
            let a_is_reference = on_a.len() > on_b.len();
            let (reference, incident) = if a_is_reference {
                (&on_a, &on_b)
            } else {
                (&on_b, &on_a)
            };
            let plane = face_normal(reference, normal);
            let first = points.len();
            for point in overlap_points(reference, incident, normal) {
                let height = plane.dot(point - reference[0]) / plane.dot(normal);
                let (distance, side) = if a_is_reference {
                    (-height, 1.0)
                } else {
                    (height, -1.0)
                };
                if distance <= margin.max(gap.distance) {
                    points.push(between(point, distance, side));
                }
            }
            let face = reduce(points.split_off(first), normal);
            points.extend(face);
        }
    }

    if points.is_empty() {
        let surface = if a.plane_normal().is_none() {
            between(feature(a, -normal)[0], gap.distance, -1.0)
        } else {
            between(feature(b, normal)[0], gap.distance, 1.0)
        };
        points.push(surface);
    }
    Some(Manifold { normal, points })
}
