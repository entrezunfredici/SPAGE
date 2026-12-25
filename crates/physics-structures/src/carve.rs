//! Découpe exacte de polyèdres convexes : perçage, et faces communes entre
//! morceaux d'une même matière.
//!
//! Une pièce percée n'est plus convexe : elle devient plusieurs morceaux
//! convexes, liés par [`crate::Fixing::Whole`]. Voir
//! `.agents/knowledge/physics/mechanics/structures.md`.

use engine_core::{DVec2, DVec3, convex_triangles};

use crate::fracture::{area, hull};

/// Ce qui dépasse de moins que cela, en m, n'est pas gardé.
const SLIVER: f64 = 1e-3;
/// Écart entre deux plans confondus, en m.
const FLAT: f64 = 1e-6;
/// Écart admis entre une face et la section d'une fixation, en m : une pièce est
/// fixée jusqu'à 3 mm de son appui.
const NEAR: f64 = 4e-3;

/// Face d'un polyèdre convexe : normale unité sortante et sommets.
#[derive(Debug, Clone)]
pub(crate) struct Side {
    normal: DVec3,
    at: f64,
    corners: Vec<DVec3>,
}

/// Section commune à deux solides, dans le repère où ils sont donnés.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Section {
    pub(crate) center: DVec3,
    /// Deux directions, puis la normale.
    pub(crate) axes: [DVec3; 3],
    /// Demi-largeurs d'un rectangle de même aire.
    pub(crate) half: [f64; 2],
}

/// Faces de l'enveloppe convexe de ces points.
pub(crate) fn sides(vertices: &[DVec3]) -> Vec<Side> {
    let mut found: Vec<Side> = Vec::new();
    for [a, b, c] in convex_triangles(vertices) {
        let Some(normal) = (b - a).cross(c - a).try_normalize() else {
            continue;
        };
        let at = normal.dot(a);
        if found
            .iter()
            .any(|s| s.normal.dot(normal) > 1.0 - 1e-9 && (s.at - at).abs() < FLAT)
        {
            continue;
        }
        let corners = vertices
            .iter()
            .copied()
            .filter(|v| (normal.dot(*v) - at).abs() < FLAT)
            .collect();
        found.push(Side {
            normal,
            at,
            corners,
        });
    }
    found
}

/// Partie d'un polyèdre convexe où `normal · p ≤ at`.
fn below(vertices: &[DVec3], normal: DVec3, at: f64) -> Vec<DVec3> {
    let height = |v: DVec3| {
        let h = normal.dot(v) - at;
        // Un sommet sur le plan reste un sommet : pas d'éclat d'arrondi.
        if h.abs() < 1e-9 { 0.0 } else { h }
    };
    let mut kept: Vec<DVec3> = vertices
        .iter()
        .copied()
        .filter(|&v| height(v) <= 0.0)
        .collect();
    // Toutes les paires de sommets : les points en trop sont dans la section,
    // dont seul le tour est gardé, l'enveloppe en volume coûtant bien plus cher.
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let mut section = Vec::new();
    for (i, &a) in vertices.iter().enumerate() {
        for &b in &vertices[i + 1..] {
            let (ha, hb) = (height(a), height(b));
            if ha * hb < 0.0 {
                let point = a + (b - a) * (ha / (ha - hb));
                section.push(DVec2::new(point.dot(u), point.dot(v)));
            }
        }
    }
    kept.extend(
        hull(&section)
            .iter()
            .map(|p| u * p.x + v * p.y + normal * at),
    );
    crate::fracture::corners(&kept)
}

/// Étendue au-delà du plan.
fn beyond(vertices: &[DVec3], normal: DVec3, at: f64) -> f64 {
    let heights = vertices.iter().map(|v| normal.dot(*v) - at);
    heights.fold(f64::NEG_INFINITY, f64::max)
}

/// Plans d'un outil, chacun le plus loin possible des précédents : les premiers
/// donnent alors de gros morceaux, et non des éclats en éventail.
fn ordered(tool: &[DVec3]) -> Vec<(DVec3, f64)> {
    let mut left: Vec<(DVec3, f64)> = sides(tool).iter().map(|s| (s.normal, s.at)).collect();
    let mut order: Vec<(DVec3, f64)> = Vec::new();
    while !left.is_empty() {
        let closeness = |plane: &(DVec3, f64)| {
            let dots = order.iter().map(|o| o.0.dot(plane.0));
            dots.fold(f64::NEG_INFINITY, f64::max)
        };
        let next = (0..left.len())
            .min_by(|&a, &b| closeness(&left[a]).total_cmp(&closeness(&left[b])))
            .unwrap_or(0);
        order.push(left.remove(next));
    }
    order
}

/// `solid` moins `tool`, deux polyèdres convexes : morceaux convexes disjoints
/// qui couvrent le reste. `None` si l'outil ne le touche pas.
pub fn subtract(solid: &[DVec3], tool: &[DVec3]) -> Option<Vec<Vec<DVec3>>> {
    let planes = ordered(tool);
    if planes.len() < 4 {
        return None;
    }
    let mut rest = solid.to_vec();
    let mut pieces = Vec::new();
    for (normal, at) in planes {
        // L'outil s'arrête avant la pièce, ou l'effleure.
        if beyond(&rest, -normal, -at) < SLIVER {
            return None;
        }
        // Une pellicule part avec le trou, sans raboter les morceaux suivants :
        // leur face ne toucherait plus celle du voisin, et la matière serait
        // coupée.
        if beyond(&rest, normal, at) < SLIVER {
            continue;
        }
        let outside = below(&rest, -normal, -at);
        if outside.len() >= 4 {
            pieces.push(outside);
        }
        rest = below(&rest, normal, at);
        if rest.len() < 4 {
            return None;
        }
    }
    Some(pieces)
}

/// Partie commune de deux polygones convexes, dans le sens direct.
fn common(subject: &[DVec2], clip: &[DVec2]) -> Vec<DVec2> {
    // Découpe de Sutherland et Hodgman (1974, cité de mémoire).
    let mut polygon = subject.to_vec();
    for (i, &a) in clip.iter().enumerate() {
        let edge = clip[(i + 1) % clip.len()] - a;
        let inside = |p: DVec2| edge.perp_dot(p - a);
        let mut next = Vec::new();
        for (j, &p) in polygon.iter().enumerate() {
            let q = polygon[(j + 1) % polygon.len()];
            let (hp, hq) = (inside(p), inside(q));
            if hp >= 0.0 {
                next.push(p);
            }
            if hp * hq < 0.0 {
                next.push(p + (q - p) * (hp / (hp - hq)));
            }
        }
        polygon = next;
    }
    polygon
}

/// Rectangle équivalent à un polygone du plan `normal · p = at`.
fn rectangle(
    polygon: &[DVec2],
    [u, v, normal]: [DVec3; 3],
    at: f64,
    least: f64,
) -> Option<Section> {
    let (mut low, mut high) = (DVec2::INFINITY, DVec2::NEG_INFINITY);
    for &p in polygon {
        (low, high) = (low.min(p), high.max(p));
    }
    let size = high - low;
    if polygon.is_empty() || size.max_element() < least {
        return None;
    }
    let boxed = size.x * size.y;
    let fill = if boxed > 0.0 {
        (area(polygon) / boxed).clamp(0.0, 1.0).sqrt()
    } else {
        1.0
    };
    // Une section oblongue en biais garde son centre de surface, pas celui de
    // sa boîte.
    let middle = centroid(polygon).unwrap_or((low + high) * 0.5);
    Some(Section {
        center: u * middle.x + v * middle.y + normal * at,
        axes: [u, v, normal],
        half: [0.5 * size.x * fill, 0.5 * size.y * fill],
    })
}

fn centroid(polygon: &[DVec2]) -> Option<DVec2> {
    let first = *polygon.first()?;
    let (mut total, mut sum) = (0.0, DVec2::ZERO);
    for pair in polygon[1..].windows(2) {
        let part = (pair[0] - first).perp_dot(pair[1] - first);
        total += part;
        sum += (first + pair[0] + pair[1]) * (part / 3.0);
    }
    (total.abs() > 1e-12).then(|| sum / total)
}

fn flat(corners: &[DVec3], u: DVec3, v: DVec3) -> Vec<DVec2> {
    let points: Vec<DVec2> = corners
        .iter()
        .map(|p| DVec2::new(p.dot(u), p.dot(v)))
        .collect();
    hull(&points)
}

/// Section par laquelle deux morceaux se touchent, face contre face ; la normale
/// va du premier vers le second.
pub(crate) fn seam(a: &[Side], b: &[Side]) -> Option<Section> {
    for one in a {
        for two in b {
            let facing = one.normal.dot(two.normal) < -1.0 + 1e-9;
            if !facing || (one.at + two.at).abs() > 10.0 * FLAT {
                continue;
            }
            let normal = one.normal;
            let base = normal.any_orthonormal_vector();
            let side = normal.cross(base);
            let shared = common(
                &flat(&one.corners, base, side),
                &flat(&two.corners, base, side),
            );
            if area(&shared) < SLIVER * SLIVER {
                continue;
            }
            // La plus longue arête donne les axes du rectangle.
            let edges = (0..shared.len()).map(|i| shared[(i + 1) % shared.len()] - shared[i]);
            let longest = edges.max_by(|x, y| x.length_squared().total_cmp(&y.length_squared()))?;
            let along = longest.normalize();
            let u = base * along.x + side * along.y;
            let v = normal.cross(u);
            let corners: Vec<DVec3> = shared.iter().map(|p| base * p.x + side * p.y).collect();
            return rectangle(&flat(&corners, u, v), [u, v, normal], one.at, 0.0);
        }
    }
    None
}

/// Vrai si la matière relie tous ces morceaux convexes, face contre face.
pub fn in_one_piece(pieces: &[Vec<DVec3>]) -> bool {
    let faces: Vec<Vec<Side>> = pieces.iter().map(|piece| sides(piece)).collect();
    let mut left: Vec<usize> = (1..pieces.len()).collect();
    let mut reached = vec![0];
    while let Some(from) = reached.pop() {
        left.retain(|&to| {
            let joined = seam(&faces[from], &faces[to]).is_some();
            if joined {
                reached.push(to);
            }
            !joined
        });
    }
    left.is_empty()
}

/// Part d'une section de fixation qui revient à ce morceau. La normale de la
/// section sort du morceau si `outwards`, y entre sinon.
pub(crate) fn footprint(vertices: &[DVec3], section: &Section, outwards: bool) -> Option<Section> {
    let [u, v, normal] = section.axes;
    let sign = if outwards { 1.0 } else { -1.0 };
    let top = beyond(vertices, normal * sign, 0.0);
    let at = normal.dot(section.center);
    if (top * sign - at).abs() > NEAR {
        return None;
    }
    let corners: Vec<DVec3> = vertices
        .iter()
        .copied()
        .filter(|p| top - normal.dot(*p) * sign < 1e-5)
        .collect();
    let middle = DVec2::new(section.center.dot(u), section.center.dot(v));
    let [hu, hv] = section.half;
    let window =
        [(-hu, -hv), (hu, -hv), (hu, hv), (-hu, hv)].map(|(x, y)| middle + DVec2::new(x, y));
    let mut found = rectangle(
        &common(&flat(&corners, u, v), &window),
        section.axes,
        at,
        5e-3,
    )?;
    // Un appui sur une arête garde une largeur, comme à la pose.
    found.half = found.half.map(|h| h.max(2.5e-3));
    Some(found)
}

#[cfg(test)]
mod tests {
    use engine_core::{ConvexHull, Shape};

    use super::*;

    fn block(low: DVec3, high: DVec3) -> Vec<DVec3> {
        (0..8)
            .map(|i| {
                let pick = |bit: usize, k: usize| if i & bit == 0 { low[k] } else { high[k] };
                DVec3::new(pick(1, 0), pick(2, 1), pick(4, 2))
            })
            .collect()
    }

    fn volume(vertices: &[DVec3]) -> f64 {
        let hull = ConvexHull::new(vertices.to_vec()).unwrap();
        hull.volume().unwrap()
    }

    /// Prisme régulier d'axe `z`.
    fn prism(sides: u32, radius: f64, low: f64, high: f64) -> Vec<DVec3> {
        [low, high]
            .into_iter()
            .flat_map(|z| {
                (0..sides).map(move |i| {
                    let angle = std::f64::consts::TAU * f64::from(i) / f64::from(sides);
                    DVec3::new(radius * angle.cos(), radius * angle.sin(), z)
                })
            })
            .collect()
    }

    #[test]
    fn a_tool_that_misses_a_face_by_a_hair_leaves_it_flush() {
        // L'outil s'arrête 0,3 mm au-dessus du bas de la plaque.
        let plate = block(DVec3::new(-1.0, -0.1, 0.0), DVec3::new(1.0, 0.1, 1.0));
        let tool = block(DVec3::new(-0.3, -0.5, 3e-4), DVec3::new(0.3, 0.5, 0.6));
        for piece in subtract(&plate, &tool).unwrap() {
            let bottom = piece.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
            assert!(bottom == 0.0 || bottom > 0.5, "{bottom}");
        }
    }

    #[test]
    fn a_hole_removes_exactly_its_volume() {
        let plate = block(DVec3::new(-1.0, -0.8, 0.0), DVec3::new(1.0, 0.8, 0.2));
        for sides in [3, 4, 6, 12] {
            // Traversant, borgne, puis sur un bord.
            for (tool, common) in [
                (prism(sides, 0.3, -0.1, 0.3), prism(sides, 0.3, 0.0, 0.2)),
                (prism(sides, 0.3, 0.05, 0.3), prism(sides, 0.3, 0.05, 0.2)),
            ] {
                let pieces = subtract(&plate, &tool).unwrap();
                let left: f64 = pieces.iter().map(|p| volume(p)).sum();
                let expected = volume(&plate) - volume(&common);
                assert!(
                    (left - expected).abs() <= 1e-9,
                    "{sides} : {left} {expected}"
                );
                assert!(pieces.len() <= sides as usize + 1);
                // Tous reliés de proche en proche par une vraie section.
                assert!(in_one_piece(&pieces));
            }
        }
        let far = block(DVec3::splat(3.0), DVec3::splat(4.0));
        assert!(subtract(&plate, &far).is_none());
        // Un outil plus gros que la pièce ne laisse rien.
        let huge = block(DVec3::splat(-2.0), DVec3::splat(2.0));
        assert!(subtract(&plate, &huge).unwrap().is_empty());
    }

    #[test]
    fn a_seam_is_the_shared_rectangle() {
        let a = sides(&block(DVec3::ZERO, DVec3::new(1.0, 1.0, 0.2)));
        let b = sides(&block(DVec3::new(1.0, 0.5, 0.0), DVec3::new(2.0, 3.0, 0.2)));
        let found = seam(&a, &b).unwrap();
        assert!((found.axes[2] - DVec3::X).length() <= 1e-12);
        assert!((found.center - DVec3::new(1.0, 0.75, 0.1)).length() <= 1e-9);
        let mut half = found.half;
        half.sort_by(f64::total_cmp);
        assert!((half[0] - 0.1).abs() <= 1e-9 && (half[1] - 0.25).abs() <= 1e-9);
        // Arête contre arête : rien de commun.
        let c = sides(&block(DVec3::new(1.0, 1.0, 0.0), DVec3::new(2.0, 2.0, 0.2)));
        assert!(seam(&a, &c).is_none());
    }

    #[test]
    fn each_piece_keeps_its_share_of_a_fixing() {
        let section = Section {
            center: DVec3::ZERO,
            axes: [DVec3::X, -DVec3::Y, -DVec3::Z],
            half: [0.5, 0.2],
        };
        let left = block(DVec3::new(-1.0, -1.0, 0.0), DVec3::new(-0.1, 1.0, 1.0));
        let found = footprint(&left, &section, true).unwrap();
        assert!((found.half[0] - 0.2).abs() <= 1e-9 && (found.half[1] - 0.2).abs() <= 1e-9);
        assert!((found.center.x + 0.3).abs() <= 1e-9);
        // Le morceau du dessus ne touche pas l'appui.
        let above = block(DVec3::new(-1.0, -1.0, 0.5), DVec3::ONE);
        assert!(footprint(&above, &section, true).is_none());
    }
}
