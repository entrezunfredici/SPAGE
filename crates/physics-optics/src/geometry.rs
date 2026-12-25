//! Traversée d'un volume par une droite.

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

/// Volume dans son propre repère. Un autre programme de rendu peut le relire par
/// [`crate::Scene::solids`].
#[derive(Debug, Clone)]
pub enum Volume {
    /// Rayon.
    Sphere(f64),
    /// Demi-hauteur et rayon, axe `z`.
    Cylinder(f64, f64),
    /// Demi-longueur du segment et rayon, axe `z`.
    Capsule(f64, f64),
    /// Demi-espaces `normale · x ≤ distance`.
    Faces(Vec<(DVec3, f64)>),
    /// Surface fermée quelconque : triangles et leur normale sortante.
    Mesh(Vec<([DVec3; 3], DVec3)>),
}

/// Volume placé dans le monde.
#[derive(Debug, Clone)]
pub(crate) struct Piece {
    center: DVec3,
    rotation: DQuat,
    volume: Volume,
    /// Rayon d'une boule autour du centre qui contient la pièce ; infini pour un
    /// demi-espace.
    reach: f64,
}

/// Volume convexe, ou maillé, d'un corps placé dans une scène.
#[derive(Debug, Clone, Copy)]
pub struct Solid<'a> {
    /// Corps auquel il appartient.
    pub body: usize,
    /// Origine de son repère.
    pub center: DVec3,
    /// Orientation de son repère.
    pub rotation: DQuat,
    /// Rayon d'une boule autour du centre qui le contient ; infini s'il est illimité.
    pub reach: f64,
    /// Sa forme.
    pub volume: &'a Volume,
}

impl Piece {
    pub(crate) fn solid(&self, body: usize) -> Solid<'_> {
        Solid {
            body,
            center: self.center,
            rotation: self.rotation,
            reach: self.reach,
            volume: &self.volume,
        }
    }

    fn new(center: DVec3, rotation: DQuat, volume: Volume, reach: f64) -> Self {
        Self {
            center,
            rotation,
            volume,
            // Marge pour les arrondis : ce test ne doit rien retirer.
            reach: reach * (1.0 + 1e-9),
        }
    }

    /// Volume limité par des triangles, sommets dans le sens direct vu de
    /// l'extérieur, relatifs au centre. `None` si le volume est nul ou négatif.
    pub(crate) fn from_mesh(
        triangles: &[[DVec3; 3]],
        center: DVec3,
        rotation: DQuat,
    ) -> Option<Self> {
        let volume: f64 = triangles.iter().map(|[a, b, c]| a.dot(b.cross(*c))).sum();
        if !(volume.is_finite() && volume > 0.0) {
            return None;
        }
        let corners = || triangles.iter().flatten();
        let reach = corners().map(|p| p.length()).fold(0.0, f64::max);
        let mesh: Vec<_> = triangles
            .iter()
            .filter_map(|&[a, b, c]| Some(([a, b, c], (b - a).cross(c - a).try_normalize()?)))
            .collect();
        // Convexe : tous les sommets derrière chaque face, à la précision des
        // maillages d'affichage (`f32`) près. Les plans sont alors plus rapides, et
        // sans fuite aux arêtes.
        let mut faces: Vec<(DVec3, f64)> = Vec::new();
        for (triangle, normal) in &mesh {
            let distance = normal.dot(triangle[0]);
            if corners().any(|p| normal.dot(*p) > distance + 1e-6 * reach) {
                return Some(Self::new(center, rotation, Volume::Mesh(mesh), reach));
            }
            if !faces.iter().any(|(n, _)| n.dot(*normal) > 1.0 - 1e-10) {
                faces.push((*normal, distance));
            }
        }
        Some(Self::new(center, rotation, Volume::Faces(faces), reach))
    }

    /// Pièces convexes d'une forme du moteur, ou `None` si l'une d'elles n'a pas
    /// de surface calculable (enveloppe plate, forme arrondie inconnue).
    pub(crate) fn from_shape(
        shape: &dyn Shape,
        center: DVec3,
        rotation: DQuat,
    ) -> Option<Vec<Self>> {
        if let Some(normal) = shape.plane_normal() {
            let volume = Volume::Faces(vec![(normal, 0.0)]);
            return Some(vec![Self::new(center, rotation, volume, f64::INFINITY)]);
        }
        if let Some((primitive, own)) = shape.oriented_primitive() {
            let (volume, reach) = match primitive {
                Primitive::Sphere { radius } => (Volume::Sphere(radius), radius),
                Primitive::Capsule {
                    half_length,
                    radius,
                } => (Volume::Capsule(half_length, radius), half_length + radius),
                Primitive::Cylinder {
                    half_height,
                    radius,
                } => (
                    Volume::Cylinder(half_height, radius),
                    half_height.hypot(radius),
                ),
                Primitive::Box { half } => {
                    let faces = [DVec3::X, DVec3::Y, DVec3::Z]
                        .into_iter()
                        .flat_map(|axis| [axis, -axis].map(|n| (n, half.dot(axis))))
                        .collect();
                    (Volume::Faces(faces), half.length())
                }
            };
            return Some(vec![Self::new(center, rotation * own, volume, reach)]);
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
        let (faces, reach) = faces(shape)?;
        Some(vec![Self::new(
            center,
            rotation,
            Volume::Faces(faces),
            reach,
        )])
    }

    /// Donne à `found` chaque portion de la droite dans la pièce ; `direction`
    /// unitaire. Une pièce convexe en a au plus une.
    pub(crate) fn spans(&self, origin: DVec3, direction: DVec3, mut found: impl FnMut(Span)) {
        let from = origin - self.center;
        let nearest = from - from.dot(direction) * direction;
        if nearest.length_squared() > self.reach * self.reach {
            return;
        }
        let back = self.rotation.inverse();
        let (o, d) = (back * from, back * direction);
        let mut found = |mut span: Span| {
            span.enter.normal = self.rotation * span.enter.normal;
            span.exit.normal = self.rotation * span.exit.normal;
            found(span);
        };
        let span = match &self.volume {
            Volume::Mesh(triangles) => return mesh(o, d, triangles, found),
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
        };
        if let Some(span) = span {
            found(span);
        }
    }
}

/// Portions d'une droite dans une surface fermée : chaque entrée va avec la sortie
/// qui la suit. Une droite qui passe par une arête peut toucher zéro ou deux
/// triangles : les doublons sont sans effet, une entrée sans sortie est ignorée.
fn mesh(o: DVec3, d: DVec3, triangles: &[([DVec3; 3], DVec3)], mut found: impl FnMut(Span)) {
    let mut sides: Vec<Side> = triangles
        .iter()
        .filter_map(|&([a, b, c], normal)| {
            // Möller et Trumbore : coordonnées barycentriques du point touché.
            let (ab, ac) = (b - a, c - a);
            let p = d.cross(ac);
            let determinant = ab.dot(p);
            if determinant == 0.0 {
                return None;
            }
            let s = (o - a) / determinant;
            let q = s.cross(ab);
            let (u, v) = (s.dot(p), d.dot(q));
            (u >= 0.0 && v >= 0.0 && u + v <= 1.0).then(|| Side {
                t: ac.dot(q),
                normal,
            })
        })
        .collect();
    sides.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut enter = None;
    for side in sides {
        if side.normal.dot(d) < 0.0 {
            enter = enter.or(Some(side));
        } else if let Some(enter) = enter.take() {
            found(Span { enter, exit: side });
        }
    }
}

/// Faces d'un polyèdre convexe, retrouvées à partir de ses sommets, et rayon qui
/// les contient.
fn faces(shape: &dyn Shape) -> Option<(Vec<(DVec3, f64)>, f64)> {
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
    let reach = points.iter().map(|p| p.length()).fold(0.0, f64::max);
    (faces.len() >= 4).then_some((faces, reach))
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
