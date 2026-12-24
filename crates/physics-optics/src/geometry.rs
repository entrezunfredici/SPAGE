//! Traversée d'un volume convexe par une droite.

use engine_core::{DQuat, DVec3, Primitive, Shape, convex_triangles};

/// Passage par une surface : distance le long du rayon et normale sortante.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Side {
    pub t: f64,
    pub normal: DVec3,
}

/// Portion d'une droite à l'intérieur d'un volume convexe.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Span {
    pub enter: Side,
    pub exit: Side,
}

const EVERYWHERE: Span = Span {
    enter: Side {
        t: f64::NEG_INFINITY,
        normal: DVec3::ZERO,
    },
    exit: Side {
        t: f64::INFINITY,
        normal: DVec3::ZERO,
    },
};

impl Span {
    /// Partie commune, ou `None` si elle est vide.
    fn clip(self, other: Self) -> Option<Self> {
        let enter = if other.enter.t > self.enter.t {
            other.enter
        } else {
            self.enter
        };
        let exit = if other.exit.t < self.exit.t {
            other.exit
        } else {
            self.exit
        };
        (enter.t < exit.t).then_some(Self { enter, exit })
    }

    /// Réunion de deux portions qui se touchent.
    fn join(self, other: Self) -> Self {
        Self {
            enter: if other.enter.t < self.enter.t {
                other.enter
            } else {
                self.enter
            },
            exit: if other.exit.t > self.exit.t {
                other.exit
            } else {
                self.exit
            },
        }
    }
}

#[derive(Debug, Clone)]
enum Volume {
    Sphere(f64),
    /// Demi-hauteur et rayon, axe `z`.
    Cylinder(f64, f64),
    /// Demi-longueur du segment et rayon, axe `z`.
    Capsule(f64, f64),
    /// Demi-espaces `normale · x ≤ distance`.
    Faces(Vec<(DVec3, f64)>),
}

/// Volume convexe placé dans le monde.
#[derive(Debug, Clone)]
pub(crate) struct Piece {
    center: DVec3,
    rotation: DQuat,
    volume: Volume,
}

impl Piece {
    /// Pièces convexes d'une forme du moteur, ou `None` si l'une d'elles n'a pas
    /// de surface calculable (enveloppe plate, forme arrondie inconnue).
    pub(crate) fn from_shape(
        shape: &dyn Shape,
        center: DVec3,
        rotation: DQuat,
    ) -> Option<Vec<Self>> {
        if let Some(normal) = shape.plane_normal() {
            return Some(vec![Self {
                center,
                rotation,
                volume: Volume::Faces(vec![(normal, 0.0)]),
            }]);
        }
        if let Some((primitive, own)) = shape.oriented_primitive() {
            let volume = match primitive {
                Primitive::Sphere { radius } => Volume::Sphere(radius),
                Primitive::Capsule {
                    half_length,
                    radius,
                } => Volume::Capsule(half_length, radius),
                Primitive::Cylinder {
                    half_height,
                    radius,
                } => Volume::Cylinder(half_height, radius),
                Primitive::Box { half } => Volume::Faces(
                    [DVec3::X, DVec3::Y, DVec3::Z]
                        .into_iter()
                        .flat_map(|axis| [axis, -axis].map(|n| (n, half.dot(axis))))
                        .collect(),
                ),
            };
            return Some(vec![Self {
                center,
                rotation: rotation * own,
                volume,
            }]);
        }
        if !shape.parts().is_empty() {
            let mut pieces = Vec::new();
            for part in shape.parts() {
                let at = center + rotation * part.offset;
                pieces.extend(Self::from_shape(part.shape.as_ref(), at, rotation)?);
            }
            return Some(pieces);
        }
        if shape.rounding() > 0.0 {
            return None;
        }
        Some(vec![Self {
            center,
            rotation,
            volume: Volume::Faces(faces(shape)?),
        }])
    }

    /// Portion du rayon dans la pièce ; `direction` unitaire.
    pub(crate) fn span(&self, origin: DVec3, direction: DVec3) -> Option<Span> {
        let back = self.rotation.inverse();
        let (o, d) = (back * (origin - self.center), back * direction);
        let mut span = match &self.volume {
            Volume::Sphere(radius) => sphere(o, d, *radius),
            Volume::Cylinder(half, radius) => cylinder(o, d, *half, *radius),
            Volume::Capsule(half, radius) => {
                let end = DVec3::Z * *half;
                [
                    sphere(o - end, d, *radius),
                    sphere(o + end, d, *radius),
                    cylinder(o, d, *half, *radius),
                ]
                .into_iter()
                .flatten()
                .reduce(Span::join)
            }
            Volume::Faces(faces) => faces
                .iter()
                .try_fold(EVERYWHERE, |span, &(normal, distance)| {
                    span.clip(half_space(o, d, normal, distance)?)
                }),
        }?;
        span.enter.normal = self.rotation * span.enter.normal;
        span.exit.normal = self.rotation * span.exit.normal;
        Some(span)
    }
}

/// Faces d'un polyèdre convexe, retrouvées à partir de ses sommets.
fn faces(shape: &dyn Shape) -> Option<Vec<(DVec3, f64)>> {
    shape.support(DVec3::X)?;
    // Le trait ne donne pas la liste des sommets : on interroge des directions
    // réparties sur la sphère (spirale de l'angle d'or). Un coin presque plat, vu
    // depuis très peu de directions, peut manquer.
    let mut points: Vec<DVec3> = Vec::new();
    let directions = 4096;
    for i in 0..directions {
        let z = 1.0 - (2.0 * i as f64 + 1.0) / directions as f64;
        let (sin, cos) = (i as f64 * 2.399_963_229_728_653).sin_cos();
        let r = (1.0 - z * z).sqrt();
        let point = shape.support(DVec3::new(r * cos, r * sin, z))?;
        if !points.contains(&point) {
            points.push(point);
        }
    }
    let mut faces: Vec<(DVec3, f64)> = Vec::new();
    for [a, b, c] in convex_triangles(&points) {
        let Some(normal) = (b - a).cross(c - a).try_normalize() else {
            continue;
        };
        // Le support donne la vraie distance de la face, même si un sommet manque.
        let distance = shape.support(normal)?.dot(normal);
        if !faces.iter().any(|(n, _)| n.dot(normal) > 1.0 - 1e-12) {
            faces.push((normal, distance));
        }
    }
    (faces.len() >= 4).then_some(faces)
}

fn half_space(o: DVec3, d: DVec3, normal: DVec3, distance: f64) -> Option<Span> {
    let (slope, height) = (d.dot(normal), o.dot(normal) - distance);
    if slope == 0.0 {
        return (height <= 0.0).then_some(EVERYWHERE);
    }
    let side = Side {
        t: -height / slope,
        normal,
    };
    Some(if slope < 0.0 {
        Span {
            enter: side,
            ..EVERYWHERE
        }
    } else {
        Span {
            exit: side,
            ..EVERYWHERE
        }
    })
}

fn sphere(o: DVec3, d: DVec3, radius: f64) -> Option<Span> {
    let along = o.dot(d);
    // Distance de l'axe calculée par le point le plus proche : précis de loin.
    let nearest = o - along * d;
    let square = radius * radius - nearest.length_squared();
    (square > 0.0).then(|| {
        let half = square.sqrt();
        let side = |t: f64, sign: f64| Side {
            t,
            normal: (nearest + sign * half * d) / radius,
        };
        Span {
            enter: side(-along - half, -1.0),
            exit: side(-along + half, 1.0),
        }
    })
}

fn cylinder(o: DVec3, d: DVec3, half_height: f64, radius: f64) -> Option<Span> {
    let caps =
        half_space(o, d, DVec3::Z, half_height)?.clip(half_space(o, d, -DVec3::Z, half_height)?)?;
    let flat = |v: DVec3| DVec3::new(v.x, v.y, 0.0);
    let (across, start) = (flat(d), flat(o));
    let speed = across.length();
    if speed < 1e-15 {
        return (start.length() < radius).then_some(caps);
    }
    let mut wall = sphere(start, across / speed, radius)?;
    wall.enter.t /= speed;
    wall.exit.t /= speed;
    caps.clip(wall)
}
