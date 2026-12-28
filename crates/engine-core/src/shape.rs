//! Formes des corps. Le contrat est ouvert : un domaine peut ajouter les siennes.
//!
//! Une forme convexe se décrit par sa **fonction support**, éventuellement
//! arrondie. Une forme creuse est un assemblage de pièces convexes. La position
//! d'un corps est son **centre de masse**, à densité uniforme.

use std::f64::consts::PI;
use std::fmt::Debug;
use std::sync::Arc;

use glam::{DMat3, DQuat, DVec3};

use crate::SimulationError;
use crate::mass::{self, MassProperties};

/// Forme simple décrite par ses dimensions : celles que les autres modules
/// (solide déformable, rendu) savent reconstruire sans connaître le trait [`Shape`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Primitive {
    /// Boule pleine.
    Sphere {
        /// Rayon (m).
        radius: f64,
    },
    /// Capsule d'axe `z` : segment `[−l, l]` élargi du rayon.
    Capsule {
        /// Demi-longueur du segment, hors calottes (m).
        half_length: f64,
        /// Rayon (m).
        radius: f64,
    },
    /// Cylindre plein d'axe `z`.
    Cylinder {
        /// Demi-hauteur (m).
        half_height: f64,
        /// Rayon (m).
        radius: f64,
    },
    /// Pavé droit aligné sur les axes de la forme.
    Box {
        /// Demi-côtés (m).
        half: DVec3,
    },
}

impl Primitive {
    /// La même forme, `factor` fois plus grande.
    pub fn scaled(&self, factor: f64) -> Self {
        match *self {
            Self::Sphere { radius } => Self::Sphere {
                radius: radius * factor,
            },
            Self::Capsule {
                half_length,
                radius,
            } => Self::Capsule {
                half_length: half_length * factor,
                radius: radius * factor,
            },
            Self::Cylinder {
                half_height,
                radius,
            } => Self::Cylinder {
                half_height: half_height * factor,
                radius: radius * factor,
            },
            Self::Box { half } => Self::Box {
                half: half * factor,
            },
        }
    }

    /// Forme utilisable par un corps.
    pub fn shape(&self) -> Result<Arc<dyn Shape>, SimulationError> {
        Ok(match *self {
            Self::Sphere { radius } => Arc::new(Sphere::new(radius)?),
            Self::Capsule {
                half_length,
                radius,
            } => Arc::new(Capsule::new(half_length, radius)?),
            Self::Cylinder {
                half_height,
                radius,
            } => Arc::new(Cylinder::new(half_height, radius)?),
            Self::Box { half } => Arc::new(Cuboid::new(half)?),
        })
    }

    /// Distance signée de `local` (point dans le repère de la forme, origine au
    /// centre) à la surface — négative à l'intérieur — et normale sortante au point
    /// le plus proche (à l'intérieur : celle de la face la plus proche). Formules
    /// analytiques, exactes ; cf. Ericson, *Real-Time Collision Detection* (2005),
    /// §5.1 pour le pavé.
    pub fn signed_distance(&self, local: DVec3) -> (f64, DVec3) {
        match *self {
            Self::Sphere { radius } => {
                let length = local.length();
                let normal = if length > 0.0 {
                    local / length
                } else {
                    DVec3::Z
                };
                (length - radius, normal)
            }
            Self::Capsule {
                half_length,
                radius,
            } => {
                let nearest = DVec3::new(0.0, 0.0, local.z.clamp(-half_length, half_length));
                let offset = local - nearest;
                let length = offset.length();
                let normal = if length > 0.0 {
                    offset / length
                } else {
                    DVec3::X
                };
                (length - radius, normal)
            }
            Self::Cylinder {
                half_height,
                radius,
            } => {
                let radial = DVec3::new(local.x, local.y, 0.0);
                let across = radial.length();
                let (qx, qz) = (across - radius, local.z.abs() - half_height);
                let side = if across > 0.0 {
                    radial / across
                } else {
                    DVec3::X
                };
                let up = DVec3::Z * 1.0_f64.copysign(local.z);
                let outside = (qx.max(0.0) * qx.max(0.0) + qz.max(0.0) * qz.max(0.0)).sqrt();
                if outside > 0.0 {
                    ((outside), (side * qx.max(0.0) + up * qz.max(0.0)) / outside)
                } else if qx >= qz {
                    (qx, side)
                } else {
                    (qz, up)
                }
            }
            Self::Box { half } => {
                let q = local.abs() - half;
                let outside = q.max(DVec3::ZERO);
                if outside.length() > 0.0 {
                    (
                        outside.length(),
                        local.signum() * outside.normalize_or_zero(),
                    )
                } else {
                    // Dedans : la face la plus proche.
                    let axis = if q.x >= q.y && q.x >= q.z {
                        0
                    } else if q.y >= q.z {
                        1
                    } else {
                        2
                    };
                    let mut normal = DVec3::ZERO;
                    normal[axis] = if local[axis] >= 0.0 { 1.0 } else { -1.0 };
                    (q[axis], normal)
                }
            }
        }
    }
}

/// Forme d'un corps, centrée sur sa position. Dimensions en mètres.
pub trait Shape: Debug + Send + Sync {
    /// Point du cœur convexe le plus éloigné dans cette direction, relatif au
    /// centre. `None` si la forme n'est pas convexe et bornée.
    fn support(&self, _direction: DVec3) -> Option<DVec3> {
        None
    }

    /// Épaisseur arrondie ajoutée tout autour du cœur.
    fn rounding(&self) -> f64 {
        0.0
    }

    /// Normale unitaire, si la forme est un plan infini.
    fn plane_normal(&self) -> Option<DVec3> {
        None
    }

    /// Description par dimensions, si la forme est une boule, une capsule, un
    /// cylindre ou un pavé.
    fn primitive(&self) -> Option<Primitive> {
        None
    }

    /// Comme [`Self::primitive`], avec la rotation propre de la forme dans le repère du
    /// corps (identité sauf pour une forme [`Oriented`]) : la forme du monde est
    /// `orientation du corps × rotation × primitive`.
    fn oriented_primitive(&self) -> Option<(Primitive, DQuat)> {
        self.primitive()
            .map(|primitive| (primitive, DQuat::IDENTITY))
    }

    /// Formes simples qui composent le corps : `(forme, décalage du centre de la
    /// forme par rapport au centre du corps, rotation de la forme dans le repère du
    /// corps)`. Une forme décrite par dimensions donne une seule entrée, un
    /// [`Compound`] celles de ses pièces ; `None` si une pièce n'a pas de
    /// description par dimensions (enveloppe convexe, plan).
    fn primitives(&self) -> Option<Vec<(Primitive, DVec3, DQuat)>> {
        self.oriented_primitive()
            .map(|(primitive, rotation)| vec![(primitive, DVec3::ZERO, rotation)])
    }

    /// Distance signée d'un point (repère du corps, origine au centre) à la forme et
    /// normale sortante, pour une forme décrite par dimensions (voir
    /// [`Primitive::signed_distance`]) ; `None` sinon.
    fn signed_distance(&self, point: DVec3) -> Option<(f64, DVec3)> {
        let (primitive, rotation) = self.oriented_primitive()?;
        let (distance, normal) = primitive.signed_distance(rotation.inverse() * point);
        Some((distance, rotation * normal))
    }

    /// Pièces d'une forme composée ; vide pour une forme simple.
    fn parts(&self) -> &[Part] {
        &[]
    }

    /// Rayon, si la forme est une sphère.
    fn sphere_radius(&self) -> Option<f64> {
        None
    }

    /// Volume et inertie autour du centre de masse, s'ils sont connus. Une
    /// forme sans ces valeurs ne tourne pas.
    fn mass_properties(&self) -> Option<MassProperties> {
        None
    }

    /// Volume en m³, s'il est fini et connu.
    fn volume(&self) -> Option<f64> {
        self.mass_properties().map(|properties| properties.volume)
    }

    /// Frottement propre de cette pièce d'un assemblage, s'il remplace celui du corps
    /// ([`Oriented::with_friction`]).
    fn friction(&self) -> Option<f64> {
        None
    }

    /// Sommets du cœur les plus avancés dans cette direction : une face, une
    /// arête ou un point. Sert à trouver les points de contact.
    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        self.support(direction).into_iter().collect()
    }
}

/// Pièce d'une forme composée.
#[derive(Debug, Clone)]
pub struct Part {
    /// Position de la pièce par rapport au centre du corps.
    pub offset: DVec3,
    /// Forme de la pièce.
    pub shape: Arc<dyn Shape>,
}

fn positive(name: &'static str, value: f64) -> Result<f64, SimulationError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(SimulationError::InvalidParameter(name, value))
    }
}

/// Points qui avancent le plus dans la direction, à 2 % de leur étendue près.
///
/// Sur une forme large et mince, ces 2 % dépassent l'épaisseur : un point
/// derrière un autre (plus en retrait que décalé de côté) appartient à la face
/// opposée et n'est pas retenu.
fn foremost(points: &[DVec3], direction: DVec3) -> Vec<DVec3> {
    let best = points
        .iter()
        .map(|p| p.dot(direction))
        .fold(f64::NEG_INFINITY, f64::max);
    let size = points.iter().map(|p| p.length()).fold(0.0, f64::max);
    let near: Vec<DVec3> = points
        .iter()
        .copied()
        .filter(|p| p.dot(direction) >= best - 0.02 * size * direction.length())
        .collect();
    let behind = |p: DVec3, q: DVec3| {
        let ahead = (q - p).dot(direction);
        ahead > 0.0 && 2.0 * ahead * ahead > (q - p).length_squared() * direction.length_squared()
    };
    near.iter()
        .copied()
        .filter(|&p| !near.iter().any(|&q| behind(p, q)))
        .collect()
}

fn diagonal(x: f64, y: f64, z: f64) -> DMat3 {
    DMat3::from_diagonal(DVec3::new(x, y, z))
}

/// `+extent` ou `-extent` selon le signe de la direction.
fn corner(direction: DVec3, extent: DVec3) -> DVec3 {
    DVec3::new(
        extent.x.copysign(direction.x),
        extent.y.copysign(direction.y),
        extent.z.copysign(direction.z),
    )
}

/// Sphère pleine : un point arrondi.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sphere {
    radius: f64,
}

impl Sphere {
    /// Le rayon doit être fini et strictement positif.
    pub fn new(radius: f64) -> Result<Self, SimulationError> {
        Ok(Self {
            radius: positive("rayon", radius)?,
        })
    }
}

impl Shape for Sphere {
    fn primitive(&self) -> Option<Primitive> {
        Some(Primitive::Sphere {
            radius: self.radius,
        })
    }

    fn support(&self, _direction: DVec3) -> Option<DVec3> {
        Some(DVec3::ZERO)
    }

    fn rounding(&self) -> f64 {
        self.radius
    }

    fn sphere_radius(&self) -> Option<f64> {
        Some(self.radius)
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        let moment = 0.4 * self.radius * self.radius;
        Some(MassProperties {
            volume: PI / 6.0 * (2.0 * self.radius).powi(3),
            inertia: diagonal(moment, moment, moment),
        })
    }
}

/// Pavé droit aligné sur les axes, donné par ses demi-côtés.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cuboid {
    half: DVec3,
}

impl Cuboid {
    /// Les trois demi-côtés doivent être finis et strictement positifs.
    pub fn new(half: DVec3) -> Result<Self, SimulationError> {
        for value in half.to_array() {
            positive("demi-côté", value)?;
        }
        Ok(Self { half })
    }
}

impl Shape for Cuboid {
    fn primitive(&self) -> Option<Primitive> {
        Some(Primitive::Box { half: self.half })
    }

    fn support(&self, direction: DVec3) -> Option<DVec3> {
        Some(corner(direction, self.half))
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        let square = self.half * self.half;
        Some(MassProperties {
            volume: 8.0 * self.half.x * self.half.y * self.half.z,
            inertia: diagonal(
                (square.y + square.z) / 3.0,
                (square.x + square.z) / 3.0,
                (square.x + square.y) / 3.0,
            ),
        })
    }

    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        let corners: Vec<DVec3> = (0..8)
            .map(|i| {
                let sign = |bit: u8| if i & bit == 0 { -1.0 } else { 1.0 };
                self.half * DVec3::new(sign(1), sign(2), sign(4))
            })
            .collect();
        foremost(&corners, direction)
    }
}

/// Capsule d'axe `z` : un segment arrondi.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    half_length: f64,
    radius: f64,
}

impl Capsule {
    /// `half_length` est la demi-longueur du segment, hors calottes.
    pub fn new(half_length: f64, radius: f64) -> Result<Self, SimulationError> {
        Ok(Self {
            half_length: positive("demi-longueur", half_length)?,
            radius: positive("rayon", radius)?,
        })
    }
}

impl Shape for Capsule {
    fn primitive(&self) -> Option<Primitive> {
        Some(Primitive::Capsule {
            half_length: self.half_length,
            radius: self.radius,
        })
    }

    fn support(&self, direction: DVec3) -> Option<DVec3> {
        Some(DVec3::new(0.0, 0.0, self.half_length.copysign(direction.z)))
    }

    fn rounding(&self) -> f64 {
        self.radius
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        let (r, length) = (self.radius, 2.0 * self.half_length);
        let cylinder = PI * r * r * length;
        let caps = 4.0 / 3.0 * PI * r * r * r;
        let volume = cylinder + caps;
        // Parts de masse du cylindre et des deux demi-sphères.
        let (c, s) = (cylinder / volume, caps / volume);
        let axial = c * r * r / 2.0 + s * 0.4 * r * r;
        let across = c * (r * r / 4.0 + length * length / 12.0)
            + s * (0.4 * r * r + length * length / 4.0 + 3.0 / 8.0 * length * r);
        Some(MassProperties {
            volume,
            inertia: diagonal(across, across, axial),
        })
    }

    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        let end = DVec3::new(0.0, 0.0, self.half_length);
        let size = direction.length();
        if direction.z.abs() <= 0.02 * size {
            vec![-end, end]
        } else {
            vec![end * 1.0_f64.copysign(direction.z)]
        }
    }
}

/// Cylindre plein d'axe `z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    half_height: f64,
    radius: f64,
}

impl Cylinder {
    /// Demi-hauteur et rayon, finis et strictement positifs.
    pub fn new(half_height: f64, radius: f64) -> Result<Self, SimulationError> {
        Ok(Self {
            half_height: positive("demi-hauteur", half_height)?,
            radius: positive("rayon", radius)?,
        })
    }
}

impl Shape for Cylinder {
    fn primitive(&self) -> Option<Primitive> {
        Some(Primitive::Cylinder {
            half_height: self.half_height,
            radius: self.radius,
        })
    }

    fn support(&self, direction: DVec3) -> Option<DVec3> {
        let side = DVec3::new(direction.x, direction.y, 0.0).normalize_or_zero() * self.radius;
        Some(side + DVec3::new(0.0, 0.0, self.half_height.copysign(direction.z)))
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        let (r, h) = (self.radius, 2.0 * self.half_height);
        let across = r * r / 4.0 + h * h / 12.0;
        Some(MassProperties {
            volume: PI * r * r * h,
            inertia: diagonal(across, across, r * r / 2.0),
        })
    }

    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        let unit = direction.normalize_or_zero();
        let end = DVec3::new(0.0, 0.0, self.half_height);
        if unit.z.abs() >= 0.999 {
            // Face : huit points du bord représentent le disque.
            let height = end * 1.0_f64.copysign(unit.z);
            (0..8)
                .map(|i| {
                    let angle = f64::from(i) * PI / 4.0;
                    height + DVec3::new(angle.cos(), angle.sin(), 0.0) * self.radius
                })
                .collect()
        } else if unit.z.abs() <= 0.02 {
            let side = DVec3::new(unit.x, unit.y, 0.0).normalize_or_zero() * self.radius;
            vec![side - end, side + end]
        } else {
            self.support(direction).into_iter().collect()
        }
    }
}

/// Enveloppe convexe de points : n'importe quel polyèdre convexe.
#[derive(Debug, Clone, PartialEq)]
pub struct ConvexHull {
    points: Vec<DVec3>,
    properties: Option<MassProperties>,
    shift: DVec3,
}

impl ConvexHull {
    /// Il faut au moins un point, tous finis. Les points sont **recentrés** sur
    /// le centre de masse du polyèdre : voir [`ConvexHull::center_offset`]. Le
    /// calcul coûte `n⁴` : destiné aux petits polyèdres.
    pub fn new(mut points: Vec<DVec3>) -> Result<Self, SimulationError> {
        if points.is_empty() || !points.iter().all(|point| point.is_finite()) {
            return Err(SimulationError::NonFiniteInput("points de l'enveloppe"));
        }
        let solid = mass::polyhedron(&points);
        let shift = solid.map_or(DVec3::ZERO, |(_, center)| center);
        for point in &mut points {
            *point -= shift;
        }
        Ok(Self {
            points,
            properties: solid.map(|(properties, _)| properties),
            shift,
        })
    }

    /// Position, dans les points fournis, du centre retenu pour le corps.
    pub fn center_offset(&self) -> DVec3 {
        self.shift
    }
}

impl Shape for ConvexHull {
    /// Un produit scalaire par sommet. Même choix que
    /// `max_by(total_cmp)` : à égalité, le dernier sommet l'emporte.
    fn support(&self, direction: DVec3) -> Option<DVec3> {
        let mut points = self.points.iter();
        let first = *points.next()?;
        let mut best = (first, first.dot(direction));
        for &point in points {
            let value = point.dot(direction);
            if value.total_cmp(&best.1).is_ge() {
                best = (point, value);
            }
        }
        Some(best.0)
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        self.properties
    }

    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        foremost(&self.points, direction)
    }
}

/// Assemblage de pièces, pour les formes creuses ou complexes.
#[derive(Debug, Clone)]
pub struct Compound {
    parts: Vec<Part>,
    properties: Option<MassProperties>,
    shift: DVec3,
}

impl Compound {
    /// Il faut au moins une pièce, à une position finie. Si toutes les pièces
    /// ont un volume, elles sont **recentrées** sur le centre de masse commun
    /// (densité uniforme, pièces sans recouvrement).
    pub fn new(parts: Vec<Part>) -> Result<Self, SimulationError> {
        let volumes = parts
            .iter()
            .map(|part| part.shape.volume())
            .collect::<Option<Vec<f64>>>();
        Self::weighted(parts, volumes.as_deref())
    }

    /// Assemblage de matières différentes : `masses` donne la masse de chaque
    /// pièce, dont chacune doit avoir des propriétés de masse.
    pub fn with_masses(parts: Vec<Part>, masses: &[f64]) -> Result<Self, SimulationError> {
        if masses.len() != parts.len() || !masses.iter().all(|m| m.is_finite() && *m > 0.0) {
            return Err(SimulationError::NonFiniteInput("masses des pièces"));
        }
        if parts
            .iter()
            .any(|part| part.shape.mass_properties().is_none())
        {
            return Err(SimulationError::IncompatibleModel(
                "une pièce n'a pas de propriétés de masse",
            ));
        }
        Self::weighted(parts, Some(masses))
    }

    fn weighted(mut parts: Vec<Part>, weights: Option<&[f64]>) -> Result<Self, SimulationError> {
        if parts.is_empty() || !parts.iter().all(|part| part.offset.is_finite()) {
            return Err(SimulationError::NonFiniteInput("pièces de l'assemblage"));
        }
        let solids: Option<Vec<MassProperties>> = parts
            .iter()
            .map(|part| part.shape.mass_properties())
            .collect();
        let mut properties = None;
        let mut shift = DVec3::ZERO;
        if let (Some(solids), Some(weights)) = (solids, weights) {
            let total: f64 = weights.iter().sum();
            for (part, weight) in parts.iter().zip(weights) {
                shift += part.offset * (weight / total);
            }
            let mut inertia = DMat3::ZERO;
            for ((part, solid), weight) in parts.iter_mut().zip(&solids).zip(weights) {
                part.offset -= shift;
                inertia += mass::shifted(solid.inertia, part.offset) * (weight / total);
            }
            let volume = solids.iter().map(|s| s.volume).sum();
            properties = Some(MassProperties { volume, inertia });
        }
        Ok(Self {
            parts,
            properties,
            shift,
        })
    }

    /// Position, dans les décalages fournis, du centre retenu pour le corps.
    pub fn center_offset(&self) -> DVec3 {
        self.shift
    }
}

impl Shape for Compound {
    /// Seulement pour une pièce unique au centre du corps : un assemblage n'a pas
    /// de description par dimensions seules.
    fn primitive(&self) -> Option<Primitive> {
        match self.parts.as_slice() {
            [part] if part.offset.length_squared() <= 1e-24 => part.shape.primitive(),
            _ => None,
        }
    }

    fn oriented_primitive(&self) -> Option<(Primitive, DQuat)> {
        match self.parts.as_slice() {
            [part] if part.offset.length_squared() <= 1e-24 => part.shape.oriented_primitive(),
            _ => None,
        }
    }

    fn primitives(&self) -> Option<Vec<(Primitive, DVec3, DQuat)>> {
        let mut all = Vec::new();
        for part in &self.parts {
            for (primitive, offset, rotation) in part.shape.primitives()? {
                all.push((primitive, part.offset + offset, rotation));
            }
        }
        Some(all)
    }

    fn parts(&self) -> &[Part] {
        &self.parts
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        self.properties
    }
}

/// Forme convexe tournée autour de son centre : permet des pièces orientées
/// dans un assemblage, et des corps fixes inclinés.
#[derive(Debug, Clone)]
pub struct Oriented {
    shape: Arc<dyn Shape>,
    rotation: DQuat,
    friction: Option<f64>,
}

impl Oriented {
    /// La forme doit être simple (ni assemblage, ni plan) et la rotation finie.
    pub fn new(shape: Arc<dyn Shape>, rotation: DQuat) -> Result<Self, SimulationError> {
        if !rotation.is_finite() || rotation.length_squared() == 0.0 {
            return Err(SimulationError::NonFiniteInput("orientation"));
        }
        if shape.support(DVec3::X).is_none() {
            return Err(SimulationError::IncompatibleModel(
                "seule une forme convexe peut être orientée",
            ));
        }
        Ok(Self {
            shape,
            rotation: rotation.normalize(),
            friction: None,
        })
    }

    /// Coefficient de frottement de cette pièce, à la place de celui du corps qui la porte :
    /// un axe glissant tient à une roue qui accroche.
    pub fn with_friction(mut self, friction: f64) -> Result<Self, SimulationError> {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(SimulationError::InvalidParameter("frottement", friction));
        }
        self.friction = Some(friction);
        Ok(self)
    }
}

impl Shape for Oriented {
    fn friction(&self) -> Option<f64> {
        self.friction
    }

    /// Seulement si la rotation est l'identité : une pièce tournée n'a pas de
    /// description par dimensions seules.
    fn primitive(&self) -> Option<Primitive> {
        let identity = self
            .rotation
            .x
            .abs()
            .max(self.rotation.y.abs())
            .max(self.rotation.z.abs())
            <= 1e-12;
        identity.then(|| self.shape.primitive()).flatten()
    }

    fn oriented_primitive(&self) -> Option<(Primitive, DQuat)> {
        self.shape
            .oriented_primitive()
            .map(|(primitive, inner)| (primitive, self.rotation * inner))
    }

    fn support(&self, direction: DVec3) -> Option<DVec3> {
        let local = self.rotation.inverse() * direction;
        self.shape.support(local).map(|point| self.rotation * point)
    }

    fn rounding(&self) -> f64 {
        self.shape.rounding()
    }

    // Une rotation autour du centre ne change pas une sphère.
    fn sphere_radius(&self) -> Option<f64> {
        self.shape.sphere_radius()
    }

    fn mass_properties(&self) -> Option<MassProperties> {
        let turn = DMat3::from_quat(self.rotation);
        self.shape.mass_properties().map(|solid| MassProperties {
            volume: solid.volume,
            inertia: turn * solid.inertia * turn.transpose(),
        })
    }

    fn feature(&self, direction: DVec3) -> Vec<DVec3> {
        self.shape
            .feature(self.rotation.inverse() * direction)
            .into_iter()
            .map(|point| self.rotation * point)
            .collect()
    }
}

/// Plan infini ; la matière est du côté opposé à la normale.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    normal: DVec3,
}

impl Plane {
    /// La normale, finie et non nulle, est normalisée.
    pub fn new(normal: DVec3) -> Result<Self, SimulationError> {
        let normal = normal
            .try_normalize()
            .ok_or(SimulationError::NonFiniteInput("normale du plan"))?;
        Ok(Self { normal })
    }
}

impl Shape for Plane {
    fn plane_normal(&self) -> Option<DVec3> {
        Some(self.normal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_thin_plate_shows_only_the_face_that_is_asked() {
        for half in [
            DVec3::new(50.0, 50.0, 0.1),
            DVec3::new(0.5, 0.5, 0.0025),
            DVec3::splat(0.2),
        ] {
            let plate = Cuboid::new(half).unwrap();
            let hull = ConvexHull::new(
                plate
                    .feature(DVec3::Z)
                    .into_iter()
                    .chain(plate.feature(-DVec3::Z))
                    .collect(),
            )
            .unwrap();
            // Droite, puis un peu penchée.
            for lean in [0.0, 1e-6, 1e-4] {
                let up = DVec3::new(lean, 0.0, 1.0).normalize();
                for shape in [&plate as &dyn Shape, &hull] {
                    let top = shape.feature(up);
                    assert_eq!(top.len(), 4, "{half} {lean}");
                    assert!(top.iter().all(|p| p.z > 0.0), "{half} {lean}");
                    assert_eq!(shape.feature(-up).len(), 4, "{half} {lean}");
                }
            }
            // La tranche garde ses quatre coins.
            assert_eq!(plate.feature(DVec3::X).len(), 4, "{half}");
        }
    }

    #[test]
    fn simple_shapes_give_their_signed_distance() {
        let sphere = Sphere::new(0.5).unwrap();
        let (d, n) = sphere.signed_distance(DVec3::new(0.0, 2.0, 0.0)).unwrap();
        assert!((d - 1.5).abs() < 1e-14 && (n - DVec3::Y).length() < 1e-14);
        let cuboid = Cuboid::new(DVec3::new(1.0, 2.0, 3.0)).unwrap();
        // Dehors, au-dessus de la face x : distance 1, normale +x.
        let (d, n) = cuboid.signed_distance(DVec3::new(2.0, 0.5, 0.5)).unwrap();
        assert!((d - 1.0).abs() < 1e-14 && (n - DVec3::X).length() < 1e-14);
        // Dedans : face la plus proche (x à 0,5 de la face).
        let (d, n) = cuboid.signed_distance(DVec3::new(0.5, 0.0, 0.0)).unwrap();
        assert!((d + 0.5).abs() < 1e-14 && (n - DVec3::X).length() < 1e-14);
        // Coin : distance √3, normale diagonale.
        let (d, n) = cuboid.signed_distance(DVec3::new(2.0, 3.0, 4.0)).unwrap();
        assert!((d - 3.0_f64.sqrt()).abs() < 1e-14);
        assert!((n - DVec3::ONE / 3.0_f64.sqrt()).length() < 1e-14);
    }

    #[test]
    fn an_oriented_shape_turns_its_distance_with_it() {
        let cuboid = Arc::new(Cuboid::new(DVec3::new(1.0, 0.5, 0.5)).unwrap());
        // Tourné de 90° autour de z : le grand côté (x) devient y.
        let oriented =
            Oriented::new(cuboid, DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2)).unwrap();
        let (d, n) = oriented.signed_distance(DVec3::new(0.0, 3.0, 0.0)).unwrap();
        assert!((d - 2.0).abs() < 1e-12 && (n - DVec3::Y).length() < 1e-12);
        let (d, _) = oriented.signed_distance(DVec3::new(3.0, 0.0, 0.0)).unwrap();
        assert!((d - 2.5).abs() < 1e-12);
    }

    #[test]
    fn a_shape_without_dimensions_has_no_signed_distance() {
        let plane = Plane::new(DVec3::Z).unwrap();
        assert!(plane.signed_distance(DVec3::ZERO).is_none());
    }

    /// Le support d'une enveloppe rend le même sommet que `max_by(total_cmp)`,
    /// égalités comprises (le dernier l'emporte) : les résultats ne changent pas.
    #[test]
    fn hull_support_picks_the_same_vertex_as_max_by() {
        // Cube (faces et arêtes donnent des égalités) et points quelconques.
        let mut points: Vec<DVec3> = (0..8)
            .map(|i| DVec3::new(f64::from(i & 1), f64::from((i >> 1) & 1), f64::from(i >> 2)))
            .collect();
        points.extend((0..20).map(|i| {
            let t = f64::from(i) * 0.7;
            DVec3::new(t.sin(), (1.3 * t).cos(), (0.4 * t).sin()) * 0.9
        }));
        let hull = ConvexHull::new(points).unwrap();
        let reference = |d: DVec3| {
            hull.points
                .iter()
                .copied()
                .max_by(|a, b| a.dot(d).total_cmp(&b.dot(d)))
        };
        let mut directions = vec![
            DVec3::X,
            DVec3::Y,
            DVec3::Z,
            -DVec3::Z,
            DVec3::ONE,
            DVec3::new(1.0, 1.0, 0.0),
        ];
        directions.extend((0..200).map(|i| {
            let t = f64::from(i) * 0.37;
            DVec3::new(t.cos(), (2.1 * t).sin(), (0.9 * t).cos())
        }));
        for d in directions {
            assert_eq!(hull.support(d), reference(d), "{d}");
        }
    }
}
