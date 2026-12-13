//! Volume, centre de masse et inertie d'un solide homogène.
//! Voir `.agents/knowledge/physics/mechanics/rotation.md`.

use glam::{DMat3, DVec2, DVec3};

/// Propriétés d'une forme homogène, autour de son centre de masse.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    /// Volume en m³.
    pub volume: f64,
    /// Tenseur d'inertie **par unité de masse** (m²), dans le repère du corps.
    pub inertia: DMat3,
}

/// Matrice du produit vectoriel : `skew(a) · v = a × v`.
pub(crate) fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(
        DVec3::new(0.0, a.z, -a.y),
        DVec3::new(-a.z, 0.0, a.x),
        DVec3::new(a.y, -a.x, 0.0),
    )
}

/// `v vᵀ`.
pub(crate) fn outer(v: DVec3) -> DMat3 {
    DMat3::from_cols(v * v.x, v * v.y, v * v.z)
}

/// Déplace l'axe d'un tenseur par unité de masse (théorème de Huygens).
pub(crate) fn shifted(inertia: DMat3, offset: DVec3) -> DMat3 {
    inertia + DMat3::IDENTITY * offset.length_squared() - outer(offset)
}

/// Enveloppe convexe 2D (chaîne monotone) : indices dans le sens direct.
pub(crate) fn convex_polygon(points: &[DVec2]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| {
        points[a]
            .x
            .total_cmp(&points[b].x)
            .then(points[a].y.total_cmp(&points[b].y))
    });
    if order.len() < 3 {
        return order;
    }
    let turn =
        |a: usize, b: usize, c: usize| (points[b] - points[a]).perp_dot(points[c] - points[a]);
    let mut hull: Vec<usize> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        for step in 0..order.len() {
            let next = order[if pass == 0 {
                step
            } else {
                order.len() - 1 - step
            }];
            while hull.len() >= start + 2
                && turn(hull[hull.len() - 2], hull[hull.len() - 1], next) <= 0.0
            {
                hull.pop();
            }
            hull.push(next);
        }
        hull.pop();
    }
    hull
}

/// Triangles de l'enveloppe convexe d'un nuage de points, orientés vers
/// l'extérieur. Vide si le nuage est plat. Coût en `n⁴` : petits polyèdres.
fn hull_triangles(points: &[DVec3]) -> Vec<[DVec3; 3]> {
    let center = points.iter().copied().sum::<DVec3>() / points.len() as f64;
    let size = points
        .iter()
        .map(|&p| (p - center).length())
        .fold(0.0, f64::max);
    let tolerance = 1e-9 * size;
    let mut planes: Vec<(DVec3, f64)> = Vec::new();
    let mut triangles = Vec::new();
    let n = points.len();
    for i in 0..n {
        for j in (i + 1)..n {
            for k in (j + 1)..n {
                let cross = (points[j] - points[i]).cross(points[k] - points[i]);
                if cross.length() <= tolerance * size {
                    continue;
                }
                let mut normal = cross.normalize();
                if normal.dot(points[i] - center) < 0.0 {
                    normal = -normal;
                }
                let height = normal.dot(points[i]);
                if points.iter().any(|&p| normal.dot(p) > height + tolerance)
                    || planes.iter().any(|&(m, h)| {
                        m.dot(normal) > 1.0 - 1e-9 && (h - height).abs() <= tolerance
                    })
                {
                    continue;
                }
                planes.push((normal, height));

                // Polygone de la face, puis découpage en éventail.
                let face: Vec<DVec3> = points
                    .iter()
                    .copied()
                    .filter(|&p| (normal.dot(p) - height).abs() <= tolerance)
                    .collect();
                let (u, v) = normal.any_orthonormal_pair();
                let flat: Vec<DVec2> = face
                    .iter()
                    .map(|&p| DVec2::new(p.dot(u), p.dot(v)))
                    .collect();
                let mut ring = convex_polygon(&flat);
                if ring.len() < 3 {
                    continue;
                }
                let area = (face[ring[1]] - face[ring[0]]).cross(face[ring[2]] - face[ring[0]]);
                if area.dot(normal) < 0.0 {
                    ring.reverse();
                }
                for step in 1..(ring.len() - 1) {
                    triangles.push([face[ring[0]], face[ring[step]], face[ring[step + 1]]]);
                }
            }
        }
    }
    triangles
}

/// Triangles de la surface de l'enveloppe convexe de points, sommets dans le
/// sens direct vu de l'extérieur. Vide si le nuage est plat. Coût en `n⁴`.
pub fn convex_triangles(points: &[DVec3]) -> Vec<[DVec3; 3]> {
    if points.len() < 4 {
        return Vec::new();
    }
    hull_triangles(points)
}

/// Volume, centre et inertie d'un polyèdre convexe, par pyramides signées
/// construites sur les triangles de sa surface. `None` s'il est plat.
pub(crate) fn polyhedron(points: &[DVec3]) -> Option<(MassProperties, DVec3)> {
    if points.len() < 4 {
        return None;
    }
    let reference = points.iter().copied().sum::<DVec3>() / points.len() as f64;
    let (mut volume, mut moment) = (0.0, DVec3::ZERO);
    let mut second = DMat3::ZERO;
    for triangle in hull_triangles(points) {
        let [a, b, c] = triangle.map(|p| p - reference);
        // Pyramide (référence, a, b, c).
        let part = a.dot(b.cross(c)) / 6.0;
        let sum = a + b + c;
        volume += part;
        moment += sum * (part / 4.0);
        second += (outer(a) + outer(b) + outer(c) + outer(sum)) * (part / 20.0);
    }
    if volume <= 0.0 || !volume.is_finite() {
        return None;
    }
    let center = moment / volume;
    let covariance = second * (1.0 / volume) - outer(center);
    let trace = covariance.x_axis.x + covariance.y_axis.y + covariance.z_axis.z;
    let properties = MassProperties {
        volume,
        inertia: DMat3::IDENTITY * trace - covariance,
    };
    Some((properties, reference + center))
}
