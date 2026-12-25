//! Échos : chemins du son qui rebondissent sur les faces planes des solides alentour.
//!
//! Des rayons partis de l'auditeur cherchent quelles suites de faces peuvent renvoyer
//! un son ; chaque suite est ensuite vérifiée exactement par la source image.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use engine_core::{DQuat, DVec3};

use crate::SOUND_SPEED;

/// Rayons lancés pour chercher les suites de faces.
const RAYS: usize = 600;
/// Rebonds au plus.
const BOUNCES: usize = 6;
/// Décollement d'un rebond, en m.
const SKIN: f64 = 1e-6;

/// Plan `normal · x = offset`, matière du côté opposé à la normale.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Face {
    pub(crate) normal: DVec3,
    pub(crate) offset: f64,
}

impl Face {
    fn mirror(&self, point: DVec3) -> DVec3 {
        point - 2.0 * (self.normal.dot(point) - self.offset) * self.normal
    }

    /// Deux faces du même plan, à 5 mm près, ont la même clé (aux bords des cases près).
    fn key(&self) -> [i64; 4] {
        let [x, y, z] = self.normal.to_array().map(|v| (v * 200.0).round() as i64);
        [x, y, z, (self.offset * 200.0).round() as i64]
    }
}

#[derive(Debug)]
pub(crate) struct Solid {
    pub(crate) id: u64,
    pub(crate) center: DVec3,
    pub(crate) radius: f64,
    pub(crate) faces: Vec<Face>,
    /// En kg/m³.
    pub(crate) density: f64,
    /// Part de l'énergie absorbée à chaque rebond.
    absorption: f64,
}

/// Ce qui entoure l'auditeur : un sol horizontal et des solides convexes.
#[derive(Debug)]
pub struct Room {
    pub(crate) ground: Option<(f64, f64)>,
    pub(crate) solids: Vec<Solid>,
    /// Aire visible par plan : un mur de briques est une seule grande face.
    areas: HashMap<[i64; 4], f64>,
}

/// Suites de faces que le son peut suivre jusqu'à l'auditeur.
#[derive(Debug)]
pub struct Routes(Vec<Vec<Face>>);

/// Comment le son passe sur un chemin.
#[derive(Debug, Clone, PartialEq)]
pub enum Passage {
    /// Sans obstacle.
    Clear,
    /// En contournant des obstacles : longueurs en plus du plus court détour, en m, et
    /// part de l'amplitude de chacune.
    Around(Vec<(f64, f64)>),
    /// À travers une paroi de cette masse par surface, en kg/m².
    Through(f64),
}

/// Un chemin du son jusqu'à l'auditeur.
#[derive(Debug, Clone)]
pub struct Echo {
    /// Longueur parcourue, en m.
    pub distance: f64,
    /// Direction d'où il arrive, unitaire.
    pub from: DVec3,
    /// Part de l'amplitude gardée par les rebonds (1 : tout). La distance n'y est pas.
    pub kept: f64,
    /// Sous cette fréquence, en Hz, la plus petite face est trop petite pour renvoyer
    /// l'onde : 6 dB de moins par octave.
    pub lowest: f64,
    /// Nombre de rebonds.
    pub bounces: usize,
    /// Obstacles sur le chemin direct.
    pub passage: Passage,
}

struct Hit {
    distance: f64,
    face: Face,
    absorption: f64,
}

/// Aire de la face `rank` d'un polyèdre convexe : un grand carré coupé par les autres.
fn area(faces: &[Face], rank: usize, size: f64) -> f64 {
    let face = faces[rank];
    let u = face.normal.any_orthonormal_vector();
    let v = face.normal.cross(u);
    let origin = face.normal * face.offset;
    let mut polygon: Vec<DVec3> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .map(|(a, b)| origin + size * (a * u + b * v))
        .into();
    for (other, cut) in faces.iter().enumerate() {
        if other == rank {
            continue;
        }
        let side = |p: DVec3| cut.normal.dot(p) - cut.offset;
        let mut kept = Vec::with_capacity(polygon.len() + 1);
        for (i, &p) in polygon.iter().enumerate() {
            let q = polygon[(i + 1) % polygon.len()];
            let (a, b) = (side(p), side(q));
            if a <= 0.0 {
                kept.push(p);
            }
            if (a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0) {
                kept.push(p + (q - p) * (a / (a - b)));
            }
        }
        polygon = kept;
        if polygon.len() < 3 {
            return 0.0;
        }
    }
    let first = polygon[0];
    let double: DVec3 = polygon
        .windows(2)
        .map(|pair| (pair[0] - first).cross(pair[1] - first))
        .sum();
    0.5 * double.length()
}

impl Room {
    /// Plein air, avec un sol à cette hauteur et cette absorption s'il y en a un.
    pub fn new(ground: Option<(f64, f64)>) -> Self {
        Self {
            ground,
            solids: Vec::new(),
            areas: HashMap::new(),
        }
    }

    /// Ajoute un polyèdre convexe donné par ses faces `normale · x ≤ distance`, dans son
    /// repère. `id` le désigne ; `radius` borne sa taille ; `absorption` est la part
    /// d'énergie perdue à chaque rebond, `density` la masse volumique.
    pub fn add(
        &mut self,
        id: u64,
        faces: &[(DVec3, f64)],
        radius: f64,
        (center, turn): (DVec3, DQuat),
        (absorption, density): (f64, f64),
    ) {
        let mut own: Vec<Face> = Vec::with_capacity(faces.len());
        for &(normal, offset) in faces {
            // Les triangles d'une même face ne comptent qu'une fois.
            let known = own.iter().any(|face| {
                face.normal.dot(normal) > 1.0 - 1e-9 && (face.offset - offset).abs() < 1e-6
            });
            if !known {
                own.push(Face { normal, offset });
            }
        }
        let areas: Vec<f64> = (0..own.len())
            .map(|rank| area(&own, rank, 2.0 * radius))
            .collect();
        for (face, area) in own.iter_mut().zip(areas) {
            face.normal = turn * face.normal;
            face.offset += face.normal.dot(center);
            *self.areas.entry(face.key()).or_insert(0.0) += area;
        }
        self.solids.push(Solid {
            id,
            center,
            radius,
            faces: own,
            density,
            absorption: absorption.clamp(0.0, 1.0),
        });
    }

    /// Première face rencontrée, sans voir le solide `skip`.
    fn hit(&self, from: DVec3, direction: DVec3, skip: Option<u64>) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        if let Some((height, absorption)) = self.ground
            && direction.z < 0.0
            && from.z > height
        {
            best = Some(Hit {
                distance: (height - from.z) / direction.z,
                face: Face {
                    normal: DVec3::Z,
                    offset: height,
                },
                absorption,
            });
        }
        for solid in &self.solids {
            if Some(solid.id) == skip {
                continue;
            }
            let toward = solid.center - from;
            let along = toward.dot(direction);
            let reach = best.as_ref().map_or(f64::INFINITY, |hit| hit.distance);
            if along < -solid.radius
                || along - solid.radius > reach
                || toward.length_squared() - along * along > solid.radius * solid.radius
            {
                continue;
            }
            let (mut enter, mut leave) = (0.0_f64, reach);
            let mut found = None;
            for face in &solid.faces {
                let speed = face.normal.dot(direction);
                let height = face.offset - face.normal.dot(from);
                if speed.abs() < 1e-12 {
                    if height < 0.0 {
                        leave = -1.0;
                    }
                } else if speed < 0.0 {
                    if height / speed > enter {
                        enter = height / speed;
                        found = Some(*face);
                    }
                } else {
                    leave = leave.min(height / speed);
                }
            }
            if enter < leave
                && let Some(face) = found
            {
                best = Some(Hit {
                    distance: enter,
                    face,
                    absorption: solid.absorption,
                });
            }
        }
        best
    }

    /// Cherche les suites de faces utiles à cet auditeur, pour toutes les sources.
    pub fn routes(&self, ear: DVec3) -> Routes {
        let mut seen = HashSet::new();
        let mut routes = Vec::new();
        for ray in 0..RAYS {
            // Directions réparties sur la sphère (spirale de Fibonacci).
            let z = 1.0 - (2.0 * ray as f64 + 1.0) / RAYS as f64;
            let angle = PI * (3.0 - 5.0_f64.sqrt()) * ray as f64;
            let flat = (1.0 - z * z).sqrt();
            let mut direction = DVec3::new(flat * angle.cos(), flat * angle.sin(), z);
            let mut from = ear;
            let mut route: Vec<Face> = Vec::new();
            let mut key = Vec::new();
            for _ in 0..BOUNCES {
                let Some(hit) = self.hit(from, direction, None) else {
                    break;
                };
                from += direction * hit.distance + hit.face.normal * SKIN;
                direction -= 2.0 * direction.dot(hit.face.normal) * hit.face.normal;
                key.push(hit.face.key());
                route.push(hit.face);
                if seen.insert(key.clone()) {
                    routes.push(route.clone());
                }
            }
        }
        Routes(routes)
    }

    /// Le son direct (droit, ou à travers puis autour des obstacles), puis les échos
    /// d'une source vers l'auditeur, du plus fort au plus faible. Le solide `own`, qui
    /// sonne, ne se gêne pas lui-même. Un écho coupé par un obstacle est perdu.
    pub fn paths(&self, routes: &Routes, ear: DVec3, source: DVec3, own: Option<u64>) -> Vec<Echo> {
        let mut echoes: Vec<Echo> = routes
            .0
            .iter()
            .filter_map(|route| self.follow(route, ear, source, own))
            .collect();
        echoes.sort_by(|a, b| (b.kept / b.distance).total_cmp(&(a.kept / a.distance)));
        let mut all = self.direct(ear, source, own);
        all.append(&mut echoes);
        all
    }

    /// Suit exactement une suite de faces ; `None` si le son n'y passe pas.
    fn follow(&self, route: &[Face], ear: DVec3, source: DVec3, own: Option<u64>) -> Option<Echo> {
        // Images successives de la source, de la dernière face à la première.
        let mut images = vec![source; route.len() + 1];
        for (rank, face) in route.iter().enumerate().rev() {
            images[rank] = face.mirror(images[rank + 1]);
        }
        let total = (images[0] - ear).length();
        let from = (images[0] - ear) / total;
        let (mut at, mut done, mut energy, mut lowest) = (ear, 0.0, 1.0, 0.0_f64);
        for (face, image) in route.iter().zip(&images) {
            let direction = (*image - at).try_normalize()?;
            let hit = self.hit(at, direction, own)?;
            if hit.face.key() != face.key() {
                return None;
            }
            // L'image doit être derrière la face.
            if hit.distance >= (*image - at).length() {
                return None;
            }
            done += hit.distance;
            energy *= 1.0 - hit.absorption;
            if let Some(area) = self.areas.get(&face.key())
                && !(self.ground.is_some_and(|(height, _)| face.offset == height)
                    && face.normal == DVec3::Z)
            {
                // Rindel : f = c a* / (2 S cos θ), a* = 2 d₁ d₂ / (d₁ + d₂).
                let span = 2.0 * done * (total - done).max(0.0) / total;
                let cosine = direction.dot(face.normal).abs();
                lowest = lowest.max(SOUND_SPEED * span / (2.0 * area * cosine).max(1e-9));
            }
            at += direction * hit.distance + hit.face.normal * SKIN;
        }
        // Dernier trajet, jusqu'à la source, sans obstacle.
        let last = source - at;
        let length = last.length();
        if let Some(direction) = last.try_normalize()
            && self
                .hit(at, direction, own)
                .is_some_and(|hit| hit.distance < length - 1e-3)
        {
            return None;
        }
        Some(Echo {
            distance: total,
            from,
            kept: energy.sqrt(),
            lowest,
            bounces: route.len(),
            passage: Passage::Clear,
        })
    }
}
