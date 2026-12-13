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
fn foremost(points: &[DVec3], direction: DVec3) -> Vec<DVec3> {
    let best = points
        .iter()
        .map(|p| p.dot(direction))
        .fold(f64::NEG_INFINITY, f64::max);
    let size = points.iter().map(|p| p.length()).fold(0.0, f64::max);
    points
        .iter()
        .copied()
        .filter(|p| p.dot(direction) >= best - 0.02 * size * direction.length())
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
    fn support(&self, direction: DVec3) -> Option<DVec3> {
        self.points
            .iter()
            .copied()
            .max_by(|a, b| a.dot(direction).total_cmp(&b.dot(direction)))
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
        })
    }
}

impl Shape for Oriented {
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
