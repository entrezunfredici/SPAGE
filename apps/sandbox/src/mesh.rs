//! Maillages unité : triangles de sommets `[position, normale]`.

use std::f32::consts::{PI, TAU};

use glam::Vec3;

use crate::outline::Outline;

/// Position puis normale.
pub type Vertex = [f32; 6];

fn vertex(position: Vec3, normal: Vec3) -> Vertex {
    [
        position.x, position.y, position.z, normal.x, normal.y, normal.z,
    ]
}

/// Deux triangles, sommets donnés dans le sens direct vu de l'extérieur.
fn quad(out: &mut Vec<Vertex>, corners: [Vec3; 4], normals: [Vec3; 4]) {
    for i in [0, 1, 2, 0, 2, 3] {
        out.push(vertex(corners[i], normals[i]));
    }
}

/// Cube de demi-côté 1.
pub fn cube() -> Vec<Vertex> {
    let mut out = Vec::new();
    for normal in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z] {
        let (u, v) = normal.any_orthonormal_pair();
        // `u × v = normal` pour un ordre direct.
        let (u, v) = if u.cross(v).dot(normal) > 0.0 {
            (u, v)
        } else {
            (v, u)
        };
        let corners = [-u - v, u - v, u + v, -u + v].map(|offset| normal + offset);
        quad(&mut out, corners, [normal; 4]);
    }
    out
}

/// Sphère de rayon 1.
pub fn sphere() -> Vec<Vertex> {
    const STACKS: u32 = 16;
    const SLICES: u32 = 24;
    let point = |stack: u32, slice: u32| {
        let polar = PI * stack as f32 / STACKS as f32 - PI / 2.0;
        let around = TAU * slice as f32 / SLICES as f32;
        Vec3::new(
            polar.cos() * around.cos(),
            polar.cos() * around.sin(),
            polar.sin(),
        )
    };
    let mut out = Vec::new();
    for stack in 0..STACKS {
        for slice in 0..SLICES {
            let corners = [
                point(stack, slice),
                point(stack, slice + 1),
                point(stack + 1, slice + 1),
                point(stack + 1, slice),
            ];
            quad(&mut out, corners, corners);
        }
    }
    out
}

/// Cylindre d'axe `z`, rayon 1, demi-hauteur 1.
pub fn cylinder() -> Vec<Vertex> {
    const SLICES: u32 = 24;
    let rim = |slice: u32| {
        let around = TAU * slice as f32 / SLICES as f32;
        Vec3::new(around.cos(), around.sin(), 0.0)
    };
    let mut out = Vec::new();
    for slice in 0..SLICES {
        let (a, b) = (rim(slice), rim(slice + 1));
        quad(
            &mut out,
            [a - Vec3::Z, b - Vec3::Z, b + Vec3::Z, a + Vec3::Z],
            [a, b, b, a],
        );
        for (cap, first, second) in [(Vec3::Z, a, b), (-Vec3::Z, b, a)] {
            for position in [cap, first + cap, second + cap] {
                out.push(vertex(position, cap));
            }
        }
    }
    out
}

/// Sommet `i` d'un polygone régulier de rayon 1.
fn corner(sides: u32, i: u32, z: f32) -> Vec3 {
    let angle = TAU * (i % sides) as f32 / sides as f32;
    Vec3::new(angle.cos(), angle.sin(), z)
}

fn triangle(out: &mut Vec<Vertex>, corners: [Vec3; 3]) {
    let [a, b, c] = corners;
    let normal = (b - a).cross(c - a).normalize_or_zero();
    out.extend(corners.map(|position| vertex(position, normal)));
}

/// Prisme d'axe `z`, rayon 1, demi-hauteur 1, à faces planes.
pub fn prism(sides: u32) -> Vec<Vertex> {
    let mut out = Vec::new();
    for i in 0..sides {
        let (a, b) = (corner(sides, i, -1.0), corner(sides, i + 1, -1.0));
        let up = 2.0 * Vec3::Z;
        triangle(&mut out, [a, b, b + up]);
        triangle(&mut out, [a, b + up, a + up]);
        triangle(&mut out, [Vec3::Z, a + up, b + up]);
        triangle(&mut out, [-Vec3::Z, b, a]);
    }
    out
}

/// Pyramide centrée sur sa masse : base de rayon 1 en `z = -1`, pointe en 3.
pub fn pyramid(sides: u32) -> Vec<Vertex> {
    let mut out = Vec::new();
    for i in 0..sides {
        let (a, b) = (corner(sides, i, -1.0), corner(sides, i + 1, -1.0));
        triangle(&mut out, [a, b, 3.0 * Vec3::Z]);
        triangle(&mut out, [-Vec3::Z, b, a]);
    }
    out
}

/// Polyèdre à faces planes donné par ses triangles, en mètres autour de son
/// centre.
pub fn polyhedron(triangles: &[[engine_core::DVec3; 3]]) -> Vec<Vertex> {
    let mut out = Vec::new();
    for corners in triangles {
        triangle(&mut out, corners.map(|p| p.as_vec3()));
    }
    out
}

/// Grand carré horizontal servant de sol.
/// Contour épaissi, de dimensions unité, centré sur son centre de masse.
pub fn custom(outline: &Outline) -> Vec<Vertex> {
    let mut points = outline.points(engine_core::DVec3::ONE);
    if let Ok(shape) = engine_core::ConvexHull::new(points.clone()) {
        for point in &mut points {
            *point -= shape.center_offset();
        }
    }
    polyhedron(&engine_core::convex_triangles(&points))
}

pub fn ground() -> Vec<Vertex> {
    const HALF: f32 = 300.0;
    let corners = [
        Vec3::new(-HALF, -HALF, 0.0),
        Vec3::new(HALF, -HALF, 0.0),
        Vec3::new(HALF, HALF, 0.0),
        Vec3::new(-HALF, HALF, 0.0),
    ];
    let mut out = Vec::new();
    quad(&mut out, corners, [Vec3::Z; 4]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangles_face_outwards() {
        let solids = [cube(), sphere(), cylinder(), ground()];
        for mesh in solids
            .into_iter()
            .chain((3..=8).flat_map(|n| [prism(n), pyramid(n)]))
        {
            for triangle in mesh.chunks(3) {
                let [a, b, c] = [0, 1, 2].map(|i| Vec3::from_slice(&triangle[i][..3]));
                let normal: Vec3 = triangle.iter().map(|v| Vec3::from_slice(&v[3..])).sum();
                let cross = (b - a).cross(c - a);
                // Les triangles aplatis des pôles sont ignorés.
                assert!(cross.length() < 1e-6 || cross.dot(normal) > 0.0);
            }
        }
    }
}
