//! Visée : où un rayon touche un objet, dans le repère de cet objet.

use std::f64::consts::{PI, TAU};

use engine_core::DVec3;

/// Volume visé : une sphère, ou un polyèdre convexe donné par ses faces
/// `normale · x ≤ distance`.
#[derive(Debug, Clone)]
pub enum Hitbox {
    Sphere(f64),
    Convex(Vec<(DVec3, f64)>),
}

impl Hitbox {
    pub fn block(half: DVec3) -> Self {
        Self::Convex(vec![
            (DVec3::X, half.x),
            (-DVec3::X, half.x),
            (DVec3::Y, half.y),
            (-DVec3::Y, half.y),
            (DVec3::Z, half.z),
            (-DVec3::Z, half.z),
        ])
    }

    /// La même forme, `factor` fois plus grande.
    pub fn scaled(&self, factor: f64) -> Self {
        match self {
            Self::Sphere(radius) => Self::Sphere(radius * factor),
            Self::Convex(faces) => {
                let grown = faces.iter().map(|&(normal, d)| (normal, d * factor));
                Self::Convex(grown.collect())
            }
        }
    }

    /// Prisme régulier dont les sommets sont aux angles `2πi/n`.
    pub fn prism(sides: u32, radius: f64, half_height: f64) -> Self {
        let inner = radius * (PI / f64::from(sides)).cos();
        let mut faces = vec![(DVec3::Z, half_height), (-DVec3::Z, half_height)];
        faces.extend((0..sides).map(|i| {
            let angle = TAU * (f64::from(i) + 0.5) / f64::from(sides);
            (DVec3::new(angle.cos(), angle.sin(), 0.0), inner)
        }));
        Self::Convex(faces)
    }

    pub fn pyramid(base: &[DVec3], apex: DVec3) -> Self {
        let mut faces = vec![(-DVec3::Z, -base[0].z)];
        for (i, &first) in base.iter().enumerate() {
            let second = base[(i + 1) % base.len()];
            let normal = (second - first).cross(apex - first).normalize();
            faces.push((normal, normal.dot(first)));
        }
        Self::Convex(faces)
    }

    /// Polyèdre convexe donné par les triangles de sa surface.
    pub fn triangles(triangles: &[[DVec3; 3]]) -> Self {
        Self::Convex(
            triangles
                .iter()
                .filter_map(|&[a, b, c]| {
                    let normal = (b - a).cross(c - a).try_normalize()?;
                    Some((normal, normal.dot(a)))
                })
                .collect(),
        )
    }

    /// Distance le long du rayon (direction unitaire) et normale de la face
    /// touchée. `None` si le rayon manque, ou part de l'intérieur.
    pub fn hit(&self, origin: DVec3, direction: DVec3) -> Option<(f64, DVec3)> {
        match self {
            Self::Sphere(radius) => {
                let along = origin.dot(direction);
                let discriminant = along * along - origin.length_squared() + radius * radius;
                let distance = -along - discriminant.max(0.0).sqrt();
                (discriminant > 0.0 && distance > 0.0)
                    .then(|| (distance, (origin + direction * distance) / *radius))
            }
            Self::Convex(faces) => {
                let (mut enter, mut leave) = (0.0_f64, f64::INFINITY);
                let mut normal = None;
                for &(face, offset) in faces {
                    let speed = face.dot(direction);
                    let height = offset - face.dot(origin);
                    if speed.abs() < 1e-12 {
                        if height < 0.0 {
                            return None;
                        }
                    } else if speed < 0.0 {
                        if height / speed > enter {
                            enter = height / speed;
                            normal = Some(face);
                        }
                    } else {
                        leave = leave.min(height / speed);
                    }
                }
                (enter <= leave).then_some(())?;
                normal.map(|normal| (enter, normal))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rays_find_the_facing_side() {
        let block = Hitbox::block(DVec3::new(1.0, 2.0, 3.0));
        let (distance, normal) = block.hit(DVec3::new(-5.0, 0.0, 0.0), DVec3::X).unwrap();
        assert_eq!((distance, normal), (4.0, -DVec3::X));
        assert!(block.hit(DVec3::new(-5.0, 3.0, 0.0), DVec3::X).is_none());
        assert!(block.hit(DVec3::new(-5.0, 0.0, 0.0), -DVec3::X).is_none());

        let ball = Hitbox::Sphere(0.5);
        let (distance, normal) = ball.hit(DVec3::new(0.0, 0.0, 2.0), -DVec3::Z).unwrap();
        assert!((distance - 1.5).abs() <= 1e-12 && (normal - DVec3::Z).length() <= 1e-12);

        let apex = DVec3::new(0.0, 0.0, 1.0);
        let base = [
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(-0.5, 0.8, 0.0),
            DVec3::new(-0.5, -0.8, 0.0),
        ];
        let pyramid = Hitbox::pyramid(&base, apex);
        let (distance, _) = pyramid.hit(DVec3::new(0.0, 0.0, 3.0), -DVec3::Z).unwrap();
        assert!((distance - 2.0).abs() <= 1e-9, "{distance}");
    }
}
