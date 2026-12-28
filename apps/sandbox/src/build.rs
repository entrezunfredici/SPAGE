//! Le pinceau de construction : forme, dimensions et matière de ce qu'on pose.

use std::f64::consts::TAU;
use std::sync::Arc;

use engine_core::{
    ConvexHull, Cuboid, Cylinder, DMat3, DQuat, DVec3, Shape, SimulationError, Sphere,
    convex_triangles,
};
use physics_structures::{Family, MATERIALS, Material};

use crate::outline::Outline;
use crate::ray::Hitbox;

/// Maillage employé pour dessiner un corps. Le nombre de côtés va de 3 à 8.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mesh {
    Cube,
    Sphere,
    Cylinder,
    Prism(u32),
    Pyramid(u32),
    /// Aperçu d'un contour sur mesure ; une fois posé, c'est un `Fragment`.
    Custom(Outline),
    /// Bouffée de flamme ou de fumée : une boule sans ombrage, à part des corps que la
    /// lumière en direct calcule.
    Puff,
    /// Morceau d'une pièce cassée ou pièce sur mesure, repéré par son numéro.
    Fragment(u64),
}

pub const MIN_SIDES: u32 = 3;
pub const MAX_SIDES: u32 = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Form {
    Block,
    Sphere,
    Cylinder,
    Prism,
    Pyramid,
    /// Contour dessiné, épaissi selon `z`.
    Custom,
}

impl Form {
    pub fn name(self) -> &'static str {
        match self {
            Self::Block => "PAVE",
            Self::Sphere => "SPHERE",
            Self::Cylinder => "CYLINDRE",
            Self::Prism => "PRISME",
            Self::Pyramid => "PYRAMIDE",
            Self::Custom => "SUR MESURE",
        }
    }

    /// Dimensions qui décrivent la forme : nom et axe de `Brush::size`.
    pub fn dimensions(self) -> &'static [(&'static str, usize)] {
        match self {
            Self::Block => &[("LARGEUR X", 0), ("PROFONDEUR Y", 1), ("HAUTEUR Z", 2)],
            Self::Custom => &[("LARGEUR X", 0), ("PROFONDEUR Y", 1), ("EPAISSEUR Z", 2)],
            Self::Sphere => &[("DIAMETRE", 0)],
            Self::Cylinder | Self::Prism | Self::Pyramid => &[("DIAMETRE", 0), ("HAUTEUR", 2)],
        }
    }
}

/// Formes standard, dans l'ordre de la molette.
pub const FORMS: [Form; 6] = [
    Form::Block,
    Form::Sphere,
    Form::Cylinder,
    Form::Prism,
    Form::Pyramid,
    Form::Custom,
];

/// Ce que règle la molette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Form,
    X,
    Y,
    Z,
    Scale,
    Sides,
    TurnX,
    TurnY,
    TurnZ,
    Family,
    Material,
}

impl Mode {
    pub const ALL: [Self; 11] = [
        Self::Form,
        Self::X,
        Self::Y,
        Self::Z,
        Self::Scale,
        Self::Sides,
        Self::TurnX,
        Self::TurnY,
        Self::TurnZ,
        Self::Family,
        Self::Material,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Form => "FORME",
            Self::X => "LARGEUR X",
            Self::Y => "PROFONDEUR Y",
            Self::Z => "HAUTEUR Z",
            Self::Scale => "TAILLE (PROPORTIONS GARDEES)",
            Self::Sides => "NOMBRE DE COTES",
            Self::TurnX => "ROTATION X",
            Self::TurnY => "ROTATION Y",
            Self::TurnZ => "ROTATION Z (VERTICALE)",
            Self::Family => "FAMILLE DE MATIERE",
            Self::Material => "MATIERE",
        }
    }

    /// Mode voisin dans la liste.
    pub fn step(self, notches: i32) -> Self {
        let index = Self::ALL.iter().position(|&m| m == self).unwrap_or(0) as i32;
        Self::ALL[(index + notches).rem_euclid(Self::ALL.len() as i32) as usize]
    }
}

/// Tout ce qu'il faut pour créer et dessiner une forme.
pub struct Model {
    /// Enveloppe : la forme elle-même si elle est convexe.
    pub shape: Arc<dyn Shape>,
    pub mesh: Mesh,
    /// Échelle appliquée au maillage unité.
    pub scale: DVec3,
    /// Volume de matière en m³.
    pub volume: f64,
    /// Un seul morceau, sauf pour un contour creux.
    pub parts: Vec<Solid>,
}

/// Morceau convexe d'un modèle.
pub struct Solid {
    pub shape: Arc<dyn Shape>,
    /// Centre du morceau, depuis celui du modèle.
    pub center: DVec3,
    pub hitbox: Hitbox,
    pub volume: f64,
    /// Sommets relatifs au centre du morceau, pour qu'il puisse se fendre ; vide
    /// pour une sphère.
    pub vertices: Vec<DVec3>,
}

/// Sommets d'un polygone régulier de rayon `radius` à l'altitude `z`.
fn ring(sides: u32, radius: f64, z: f64) -> impl Iterator<Item = DVec3> {
    (0..sides).map(move |i| {
        let angle = TAU * f64::from(i) / f64::from(sides);
        DVec3::new(radius * angle.cos(), radius * angle.sin(), z)
    })
}

/// Modèle d'un contour épaissi, de dimensions hors tout `size`.
fn extruded(outline: Outline, size: DVec3) -> Result<Model, SimulationError> {
    let solids = outline.solids(size);
    let parts = solids
        .iter()
        .map(|points| {
            let shape = ConvexHull::new(points.clone())?;
            let center = shape.center_offset();
            let vertices: Vec<DVec3> = points.iter().map(|&p| p - center).collect();
            Ok(Solid {
                center,
                hitbox: Hitbox::triangles(&convex_triangles(&vertices)),
                volume: shape.volume().unwrap_or(0.0),
                shape: Arc::new(shape),
                vertices,
            })
        })
        .collect::<Result<Vec<_>, SimulationError>>()?;
    let shape: Arc<dyn Shape> = match &parts[..] {
        [only] => only.shape.clone(),
        _ => Arc::new(Envelope(solids.concat())),
    };
    Ok(Model {
        shape,
        mesh: Mesh::Custom(outline),
        scale: size,
        volume: parts.iter().map(|part| part.volume).sum(),
        parts,
    })
}

/// Enveloppe convexe de points **sans** les recentrer : elle sert à placer une
/// forme creuse, pas à la simuler.
#[derive(Debug)]
struct Envelope(Vec<DVec3>);

impl Shape for Envelope {
    fn support(&self, direction: DVec3) -> Option<DVec3> {
        let points = self.0.iter().copied();
        points.max_by(|a, b| a.dot(direction).total_cmp(&b.dot(direction)))
    }
}

/// Construit un modèle ; pour la forme sur mesure, avec le contour par défaut
/// (voir [`Brush::model`]). Les dimensions sont en mètres : côtés d'un pavé, sinon
/// diamètre (`size.x`) et hauteur (`size.z`).
pub fn model(form: Form, size: DVec3, sides: u32) -> Result<Model, SimulationError> {
    let half = size * 0.5;
    let radius = half.x;
    let (shape, mesh, scale, hitbox): (Arc<dyn Shape>, _, _, _) = match form {
        Form::Block => (
            Arc::new(Cuboid::new(half)?),
            Mesh::Cube,
            half,
            Hitbox::block(half),
        ),
        Form::Sphere => (
            Arc::new(Sphere::new(radius)?),
            Mesh::Sphere,
            DVec3::splat(radius),
            Hitbox::Sphere(radius),
        ),
        Form::Cylinder => (
            Arc::new(Cylinder::new(half.z, radius)?),
            Mesh::Cylinder,
            DVec3::new(radius, radius, half.z),
            // Visée approchée par un prisme à 24 côtés.
            Hitbox::prism(24, radius, half.z),
        ),
        Form::Prism => {
            let points = ring(sides, radius, -half.z)
                .chain(ring(sides, radius, half.z))
                .collect();
            (
                Arc::new(ConvexHull::new(points)?),
                Mesh::Prism(sides),
                DVec3::new(radius, radius, half.z),
                Hitbox::prism(sides, radius, half.z),
            )
        }
        Form::Pyramid => {
            // Le centre de masse est au quart de la hauteur au-dessus de la base.
            let quarter = size.z / 4.0;
            let apex = DVec3::new(0.0, 0.0, 3.0 * quarter);
            let base: Vec<DVec3> = ring(sides, radius, -quarter).collect();
            let hitbox = Hitbox::pyramid(&base, apex);
            let mut points = base;
            points.push(apex);
            (
                Arc::new(ConvexHull::new(points)?),
                Mesh::Pyramid(sides),
                DVec3::new(radius, radius, quarter),
                hitbox,
            )
        }
        Form::Custom => return extruded(Outline::default(), size),
    };
    let volume = shape.volume().unwrap_or(0.0);
    let vertices = match form {
        Form::Block => (0..8)
            .map(|i| {
                let sign = |bit: u8| if i & bit == 0 { -1.0 } else { 1.0 };
                half * DVec3::new(sign(1), sign(2), sign(4))
            })
            .collect(),
        Form::Sphere => Vec::new(),
        Form::Custom => unreachable!("rendu plus haut"),
        // Douze côtés suffisent pour fendre un cylindre.
        Form::Cylinder => ring(12, radius, -half.z)
            .chain(ring(12, radius, half.z))
            .collect(),
        Form::Prism => ring(sides, radius, -half.z)
            .chain(ring(sides, radius, half.z))
            .collect(),
        Form::Pyramid => {
            let quarter = size.z / 4.0;
            ring(sides, radius, -quarter)
                .chain([DVec3::new(0.0, 0.0, 3.0 * quarter)])
                .collect()
        }
    };
    Ok(Model {
        shape: shape.clone(),
        mesh,
        scale,
        volume,
        parts: vec![Solid {
            shape,
            center: DVec3::ZERO,
            hitbox,
            volume,
            vertices,
        }],
    })
}

/// Angle d'un cran de molette : 15 degrés.
const TURN: f64 = TAU / 24.0;

/// Côtés d'un trou rond. Chacun ajoute un morceau à l'objet percé, et leur nombre
/// est limité.
const ROUND_HOLE: u32 = 8;

/// Pas de réglage des dimensions et de la grille, en mètres.
const STEP: f64 = 0.1;
const SMALLEST: f64 = 0.1;
const LARGEST: f64 = 2.0;
/// Limites d'une dimension écrite au clavier, en mètres. En dessous de 5 mm, deux
/// faces ne se recouvrent plus assez pour être fixées (`Structures::touching`).
pub const THINNEST: f64 = 0.005;
pub const LONGEST: f64 = 100.0;

/// Longueur au millimètre, sans zéros inutiles.
pub fn metres(value: f64) -> String {
    let text = format!("{value:.3}");
    let short = text.trim_end_matches('0');
    if short.ends_with('.') {
        format!("{short}0")
    } else {
        short.to_string()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Brush {
    pub form: Form,
    /// Côtés d'un pavé ; sinon diamètre (`x`) et hauteur (`z`), en mètres.
    pub size: DVec3,
    pub sides: u32,
    /// Contour de la forme sur mesure.
    pub outline: Outline,
    pub material: &'static Material,
    /// Rotations autour des axes fixes de la scène, en radians, appliquées dans
    /// l'ordre `x`, `y`, puis `z` (la verticale).
    pub angles: DVec3,
    /// Grille.
    pub snap: bool,
    /// Attraction vers les pièces voisines (`scene/magnet.rs`), selon les
    /// paramètres du joueur.
    pub magnet: bool,
}

impl Default for Brush {
    fn default() -> Self {
        Self {
            form: Form::Block,
            size: DVec3::splat(0.4),
            sides: 6,
            outline: Outline::default(),
            material: &MATERIALS[0],
            angles: DVec3::ZERO,
            snap: true,
            magnet: false,
        }
    }
}

/// Élément voisin dans une liste circulaire.
fn neighbour<T: Copy + PartialEq>(list: &[T], current: T, notches: i32) -> T {
    let index = list.iter().position(|&item| item == current).unwrap_or(0) as i32;
    list[(index + notches).rem_euclid(list.len() as i32) as usize]
}

/// Angle tourné de `notches` crans, ramené dans un tour, sans dérive.
fn turned(angle: f64, notches: i32) -> f64 {
    ((angle / TURN).round() + f64::from(notches)).rem_euclid(24.0) * TURN
}

/// Dimension ajustée de `notches` pas, sans dérive des sommes décimales. Une
/// dimension écrite hors des limites de la molette peut y revenir ou rester.
fn resized(value: f64, notches: i32) -> f64 {
    (((value / STEP).round() + f64::from(notches)) * STEP)
        .clamp(SMALLEST.min(value), LARGEST.max(value))
}

impl Brush {
    /// Applique la molette dans ce mode.
    pub fn adjust(&mut self, mode: Mode, notches: i32) {
        match mode {
            Mode::Form => self.form = neighbour(&FORMS, self.form, notches),
            Mode::X => self.resize(0, notches),
            Mode::Y => self.resize(1, notches),
            Mode::Z => self.resize(2, notches),
            Mode::Scale if self.is_fixed() => {}
            Mode::Scale => {
                let largest = self.size.max_element();
                let factor = resized(largest, notches) / largest;
                let least = self.size.min(DVec3::splat(SMALLEST));
                let most = self.size.max(DVec3::splat(LARGEST));
                self.size = (self.size * factor).clamp(least, most);
            }
            Mode::Sides => {
                let count = (MAX_SIDES - MIN_SIDES + 1) as i32;
                let rank = (self.sides - MIN_SIDES) as i32 + notches;
                self.sides = MIN_SIDES + rank.rem_euclid(count) as u32;
            }
            Mode::TurnX => self.angles.x = turned(self.angles.x, notches),
            Mode::TurnY => self.angles.y = turned(self.angles.y, notches),
            Mode::TurnZ => self.angles.z = turned(self.angles.z, notches),
            Mode::Family => {
                let family = neighbour(&Family::ALL, self.material.family, notches);
                if let Some(first) = MATERIALS.iter().find(|m| m.family == family) {
                    self.material = first;
                }
            }
            Mode::Material => {
                let same: Vec<&'static Material> = MATERIALS
                    .iter()
                    .filter(|m| m.family == self.material.family)
                    .collect();
                let index = same
                    .iter()
                    .position(|m| m.name == self.material.name)
                    .unwrap_or(0) as i32;
                self.material = same[(index + notches).rem_euclid(same.len() as i32) as usize];
            }
        }
    }

    /// Forme sur mesure dessinée à sa taille, qui ne se règle pas.
    pub fn is_fixed(&self) -> bool {
        self.form == Form::Custom && self.outline.plan().fixed
    }

    /// Change la dimension de cet axe de `notches` pas.
    pub fn resize(&mut self, axis: usize, notches: i32) {
        if self.is_fixed() {
            return;
        }
        self.size[axis] = resized(self.size[axis], notches);
    }

    pub fn orientation(&self) -> DQuat {
        DQuat::from_rotation_z(self.angles.z)
            * DQuat::from_rotation_y(self.angles.y)
            * DQuat::from_rotation_x(self.angles.x)
    }

    pub fn model(&self) -> Result<Model, SimulationError> {
        match self.form {
            Form::Custom => extruded(self.outline, self.size),
            form => model(form, self.size, self.sides),
        }
    }

    /// L'outil qui perce un trou de cette forme : sommets de polyèdres convexes
    /// autour de son centre. Un cylindre laisse passer une tige du même
    /// diamètre. `None` pour une sphère : ses faces seraient trop nombreuses.
    pub fn tool(&self) -> Option<Vec<Vec<DVec3>>> {
        if self.form == Form::Cylinder {
            // Côtés tangents au cylindre, et non dessinés dedans.
            let half = self.size * 0.5;
            let radius = half.x / (0.5 * TAU / f64::from(ROUND_HOLE)).cos();
            let rings = [-half.z, half.z].map(|z| ring(ROUND_HOLE, radius, z));
            return Some(vec![rings.into_iter().flatten().collect()]);
        }
        let model = self.model().ok()?;
        let tool: Vec<Vec<DVec3>> = model
            .parts
            .iter()
            .map(|part| part.vertices.iter().map(|&v| part.center + v).collect())
            .collect();
        tool.iter().all(|points| points.len() >= 4).then_some(tool)
    }

    /// Orientation du trou percé dans une face : la hauteur de la forme entre dans
    /// la matière ; sur un mur, sa largeur reste horizontale.
    pub fn drilling(&self, normal: DVec3) -> DQuat {
        let across = DVec3::Z.cross(normal);
        let right = if across.length() > 1e-6 {
            across.normalize()
        } else {
            DVec3::X
        };
        let frame = DMat3::from_cols(right, normal.cross(right), normal);
        DQuat::from_mat3(&frame).normalize() * self.orientation()
    }

    /// Centre du trou : la forme part de la surface et s'enfonce de toute sa
    /// hauteur. Son dessus dépasse de 2 mm, pour ne pas laisser de pellicule.
    pub fn sunk(&self, tool: &[Vec<DVec3>], turn: DQuat, point: DVec3, normal: DVec3) -> DVec3 {
        let anchor = self.snapped(point, normal);
        let heights = tool.iter().flatten().map(|&v| (turn * v).dot(normal));
        let top = heights.fold(f64::NEG_INFINITY, f64::max);
        anchor - normal * (top - 2e-3)
    }

    /// Traits de la grille autour du point visé, sur sa surface : centre, orientation et
    /// demi-dimensions (m) de chacun, et vrai tous les mètres. Aucun sans grille.
    pub fn grid(&self, point: DVec3, normal: DVec3) -> Vec<(DVec3, DQuat, DVec3, bool)> {
        /// Traits de chaque côté du point.
        const AROUND: i32 = 10;
        // La grille suit les axes du monde : rien à montrer sur une surface de travers.
        let Some(axis) = (0..3).find(|&k| normal[k].abs() > 0.999) else {
            return Vec::new();
        };
        if !self.snap {
            return Vec::new();
        }
        let center = self.snapped(point, normal) + 5e-3 * normal;
        let sides = [(axis + 1) % 3, (axis + 2) % 3];
        let half = f64::from(AROUND) * STEP;
        let mut lines = Vec::new();
        for (across, length) in [(sides[0], sides[1]), (sides[1], sides[0])] {
            for k in -AROUND..=AROUND {
                let mut at = center;
                at[across] += f64::from(k) * STEP;
                let metre = (at[across] / STEP).round() as i64 % 10 == 0;
                let mut size = DVec3::splat(if metre { 8e-3 } else { 4e-3 });
                size[length] = half;
                size[axis] = 1e-3;
                lines.push((at, DQuat::IDENTITY, size, metre));
            }
        }
        lines
    }

    /// Point de la surface, ramené à la grille si elle est active.
    fn snapped(&self, point: DVec3, normal: DVec3) -> DVec3 {
        if !self.snap {
            return point;
        }
        let rounded = (point / STEP).round() * STEP;
        // Rester sur la surface après l'arrondi.
        rounded - normal * normal.dot(rounded - point)
    }

    pub fn mass(&self, volume: f64) -> f64 {
        self.material.density * volume
    }

    /// Centre où poser la forme contre la surface visée.
    pub fn center(&self, shape: &dyn Shape, point: DVec3, normal: DVec3) -> DVec3 {
        let anchor = self.snapped(point, normal);
        // Étendue de la forme du côté de la surface.
        let towards = self.orientation().inverse() * -normal;
        let reach = shape
            .support(towards)
            .map_or(0.0, |p| p.dot(towards) + shape.rounding());
        anchor + normal * (reach + 1e-3)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    #[test]
    fn volumes_of_every_form_are_exact() {
        let size = DVec3::new(0.4, 0.6, 0.5);
        let volume = |form, sides| model(form, size, sides).unwrap().volume;
        assert!((volume(Form::Block, 6) - 0.4 * 0.6 * 0.5).abs() <= 1e-12);
        assert!((volume(Form::Sphere, 6) - PI / 6.0 * 0.4_f64.powi(3)).abs() <= 1e-12);
        assert!((volume(Form::Cylinder, 6) - PI * 0.04 * 0.5).abs() <= 1e-12);
        // Aire d'un polygone régulier : n/2 r² sin(2π/n).
        for sides in MIN_SIDES..=MAX_SIDES {
            let n = f64::from(sides);
            let area = n / 2.0 * 0.04 * (TAU / n).sin();
            assert!((volume(Form::Prism, sides) - area * 0.5).abs() <= 1e-12);
            assert!((volume(Form::Pyramid, sides) - area * 0.5 / 3.0).abs() <= 1e-12);
        }
    }

    #[test]
    fn a_drawn_outline_has_its_exact_volume_and_center() {
        // Triangle rectangle : aire `ab/2`, centre au tiers.
        let brush = Brush {
            form: Form::Custom,
            outline: Outline::new(&[(3, 2), (9, 2), (3, 14)]).unwrap(),
            size: DVec3::new(0.6, 1.2, 0.05),
            ..Brush::default()
        };
        let model = brush.model().unwrap();
        assert!((model.volume - 0.6 * 1.2 / 2.0 * 0.05).abs() <= 1e-12);
        let low = (model.parts[0].vertices.iter()).fold(DVec3::INFINITY, |low, &v| low.min(v));
        assert!(
            (low - DVec3::new(-0.2, -0.4, -0.025)).length() <= 1e-12,
            "{low}"
        );
        // Visée : la face du dessus est à la bonne hauteur.
        let (distance, normal) = model.parts[0].hitbox.hit(DVec3::Z, -DVec3::Z).unwrap();
        assert!((distance - 0.975).abs() <= 1e-12 && (normal - DVec3::Z).length() <= 1e-12);
    }

    #[test]
    fn a_hollow_shape_is_balanced_around_its_center() {
        // Un L : 6 × 2 cases en bas, 2 × 6 au-dessus.
        let nodes = [(0, 0), (6, 0), (6, 2), (2, 2), (2, 8), (0, 8)];
        let brush = Brush {
            form: Form::Custom,
            outline: Outline::new(&nodes).unwrap(),
            size: DVec3::new(0.6, 0.8, 0.1),
            ..Brush::default()
        };
        let model = brush.model().unwrap();
        assert_eq!(model.parts.len(), 2);
        assert!((model.volume - 0.24 * 0.1).abs() <= 1e-12);
        let sum: DVec3 = model.parts.iter().map(|p| p.center * p.volume).sum();
        assert!(sum.length() <= 1e-12, "{sum}");
        // Posé debout ou à plat, il touche la surface par son enveloppe.
        let top = model.shape.support(DVec3::Y).unwrap().y;
        let low = model.shape.support(-DVec3::Y).unwrap().y;
        assert!((top - low - 0.8).abs() <= 1e-12);
    }

    #[test]
    fn a_drill_enters_the_surface_by_its_height() {
        let brush = Brush {
            form: Form::Cylinder,
            size: DVec3::new(0.2, 0.2, 0.3),
            snap: false,
            ..Brush::default()
        };
        let tool = brush.tool().unwrap();
        for normal in [DVec3::Z, -DVec3::Z, DVec3::X, -DVec3::Y] {
            let point = DVec3::new(1.0, 2.0, 3.0);
            let turn = brush.drilling(normal);
            let center = brush.sunk(&tool, turn, point, normal);
            let depths = tool[0]
                .iter()
                .map(|&v| (center + turn * v - point).dot(normal));
            let (low, high) = depths.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), d| {
                (a.min(d), b.max(d))
            });
            assert!((low + 0.298).abs() <= 1e-12 && (high - 0.002).abs() <= 1e-12);
        }
        let ball = Brush {
            form: Form::Sphere,
            ..brush
        };
        assert!(ball.tool().is_none());
    }

    #[test]
    fn the_wheel_adjusts_the_selected_setting() {
        let mut brush = Brush::default();
        brush.adjust(Mode::X, 50);
        assert!((brush.size.x - LARGEST).abs() <= 1e-12);
        brush.adjust(Mode::X, -50);
        assert!((brush.size.x - SMALLEST).abs() <= 1e-12);
        brush.adjust(Mode::Y, 3);
        assert!((brush.size.y - 0.7).abs() <= 1e-12);
        brush.adjust(Mode::Form, -1);
        assert_eq!(brush.form, Form::Custom);
        brush.adjust(Mode::Family, 1);
        assert_eq!(brush.material.family, Family::Stone);
        brush.adjust(Mode::Material, -1);
        assert_eq!(brush.material.name, "BRIQUE");
        brush.adjust(Mode::Sides, 3);
        assert_eq!(brush.sides, 3);
        assert_eq!(Mode::Form.step(-1), Mode::Material);
        // Un cran en arrière fait le tour ; 24 crans reviennent au départ.
        brush.adjust(Mode::TurnX, -1);
        assert!((brush.angles.x.to_degrees() - 345.0).abs() <= 1e-9);
        brush.adjust(Mode::TurnX, 26);
        assert!((brush.angles.x - TURN).abs() <= 1e-12);
    }

    #[test]
    fn a_shape_turned_on_every_axis_rests_on_the_aimed_surface() {
        let mut brush = Brush {
            size: DVec3::new(0.2, 0.6, 1.0),
            snap: false,
            ..Brush::default()
        };
        // Quart de tour autour de x puis de z : la hauteur se couche selon x.
        brush.adjust(Mode::TurnX, 6);
        brush.adjust(Mode::TurnZ, 6);
        let turn = brush.orientation();
        assert!((turn * DVec3::Z - DVec3::X).length() <= 1e-12);
        assert!((turn * DVec3::X - DVec3::Y).length() <= 1e-12);

        // Angles quelconques : le point le plus bas touche le sol.
        brush.adjust(Mode::TurnX, -4);
        brush.adjust(Mode::TurnY, 3);
        brush.adjust(Mode::TurnZ, 1);
        let model = brush.model().unwrap();
        let center = brush.center(model.shape.as_ref(), DVec3::ZERO, DVec3::Z);
        let lowest = model.parts[0]
            .vertices
            .iter()
            .map(|&v| (center + brush.orientation() * v).z)
            .fold(f64::INFINITY, f64::min);
        assert!((lowest - 1e-3).abs() <= 1e-9, "{lowest}");
    }
}
