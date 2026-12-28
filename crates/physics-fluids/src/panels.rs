//! Pression d'un souffle sur un corps.

use std::f64::consts::PI;

use engine_core::{DQuat, DVec3, Primitive, Shape, convex_triangles};

use crate::Blast;

/// Morceaux par côté d'une face de pavé, et autour d'un cylindre.
const ALONG: usize = 3;
const AROUND: usize = 12;
/// Points d'une boule.
const SPOTS: usize = 48;
/// Distances à la surface, en mailles, où la pression est cherchée.
const PROBES: [f64; 3] = [0.5, 1.0, 1.5];

/// Morceau de surface, dans le repère du corps.
#[derive(Debug, Clone, Copy)]
struct Panel {
    center: DVec3,
    normal: DVec3,
    area: f64,
}

/// Surface d'un corps, découpée pour y sommer la pression d'un [`Blast`].
#[derive(Debug, Clone)]
pub struct Panels {
    panels: Vec<Panel>,
    /// Rayon de la boule qui contient le corps.
    reach: f64,
    solid: Solid,
}

/// Volume du corps, dans son repère.
#[derive(Debug, Clone)]
enum Solid {
    Parts(Vec<(Primitive, DVec3, DQuat)>),
    /// Normales sortantes et distances des plans d'une forme convexe.
    Convex(Vec<(DVec3, f64)>),
}

fn sphere(radius: f64) -> Vec<Panel> {
    let golden = PI * (3.0 - 5f64.sqrt());
    (0..SPOTS)
        .map(|k| {
            let z = 1.0 - (2.0 * k as f64 + 1.0) / SPOTS as f64;
            let turn = golden * k as f64;
            let flat = (1.0 - z * z).sqrt();
            let normal = DVec3::new(flat * turn.cos(), flat * turn.sin(), z);
            Panel {
                center: radius * normal,
                normal,
                area: 4.0 * PI * radius * radius / SPOTS as f64,
            }
        })
        .collect()
}

fn cuboid(half: DVec3) -> Vec<Panel> {
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    let at = |k: usize| (2.0 * k as f64 + 1.0) / ALONG as f64 - 1.0;
    let mut panels = Vec::new();
    for a in 0..3 {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        let area = 4.0 * half[b] * half[c] / (ALONG * ALONG) as f64;
        for sign in [-1.0, 1.0] {
            let normal = sign * axes[a];
            for k in 0..ALONG * ALONG {
                let [u, v] = [k % ALONG, k / ALONG].map(at);
                let center = half[a] * normal + u * half[b] * axes[b] + v * half[c] * axes[c];
                panels.push(Panel {
                    center,
                    normal,
                    area,
                });
            }
        }
    }
    panels
}

/// Côté d'un cylindre d'axe `z`.
fn barrel(half: f64, radius: f64) -> Vec<Panel> {
    (0..AROUND * ALONG)
        .map(|k| {
            let turn = 2.0 * PI * (k % AROUND) as f64 / AROUND as f64;
            let z = half * ((2.0 * (k / AROUND) as f64 + 1.0) / ALONG as f64 - 1.0);
            let normal = DVec3::new(turn.cos(), turn.sin(), 0.0);
            Panel {
                center: radius * normal + z * DVec3::Z,
                normal,
                area: 4.0 * PI * radius * half / (AROUND * ALONG) as f64,
            }
        })
        .collect()
}

fn surface(primitive: &Primitive) -> Vec<Panel> {
    match *primitive {
        Primitive::Sphere { radius } => sphere(radius),
        Primitive::Box { half } => cuboid(half),
        Primitive::Capsule {
            half_length,
            radius,
        } => {
            let mut panels = barrel(half_length, radius);
            panels.extend(sphere(radius).into_iter().map(|mut p| {
                p.center.z += half_length.copysign(p.normal.z);
                p
            }));
            panels
        }
        Primitive::Cylinder {
            half_height,
            radius,
        } => {
            let mut panels = barrel(half_height, radius);
            for sign in [-1.0, 1.0] {
                // Deux couronnes de même aire.
                for (k, share) in (0..AROUND).map(|k| (k, [0.5f64, 0.866][k % 2])) {
                    let turn = 2.0 * PI * k as f64 / AROUND as f64;
                    let flat = radius * share * DVec3::new(turn.cos(), turn.sin(), 0.0);
                    panels.push(Panel {
                        center: flat + sign * half_height * DVec3::Z,
                        normal: sign * DVec3::Z,
                        area: PI * radius * radius / AROUND as f64,
                    });
                }
            }
            panels
        }
    }
}

impl Panels {
    /// Surface de `shape`, décrite par ses dimensions ; `None` pour une autre forme : voir
    /// [`Self::convex`].
    pub fn new(shape: &dyn Shape) -> Option<Self> {
        let parts = shape.primitives()?;
        let mut panels = Vec::new();
        for (rank, (primitive, offset, turn)) in parts.iter().enumerate() {
            for mut panel in surface(primitive) {
                panel.center = *offset + *turn * panel.center;
                panel.normal = *turn * panel.normal;
                // Une face cachée contre une autre pièce ne reçoit rien.
                let hidden = parts.iter().enumerate().any(|(other, (p, o, t))| {
                    other != rank && p.signed_distance(t.inverse() * (panel.center - *o)).0 < 1e-6
                });
                if !hidden {
                    panels.push(panel);
                }
            }
        }
        Some(Self::of(panels, Solid::Parts(parts)))
    }

    /// Surface de l'enveloppe convexe de `vertices`, donnés dans le repère du corps.
    pub fn convex(vertices: &[DVec3]) -> Self {
        let mut panels = Vec::new();
        let mut planes = Vec::new();
        for [a, b, c] in convex_triangles(vertices) {
            let normal = (b - a).cross(c - a);
            let area = 0.5 * normal.length();
            let normal = normal.normalize_or_zero();
            planes.push((normal, normal.dot(a)));
            let [ab, bc, ca] = [0.5 * (a + b), 0.5 * (b + c), 0.5 * (c + a)];
            for corners in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
                panels.push(Panel {
                    center: corners.iter().sum::<DVec3>() / 3.0,
                    normal,
                    area: 0.25 * area,
                });
            }
        }
        Self::of(panels, Solid::Convex(planes))
    }

    fn of(panels: Vec<Panel>, solid: Solid) -> Self {
        let reach = (panels.iter())
            .map(|p| p.center.length() + 2.0 * p.area.sqrt())
            .fold(0.0, f64::max);
        Self {
            panels,
            reach,
            solid,
        }
    }

    /// Rayon d'une boule autour du centre qui contient le corps, en m.
    pub fn reach(&self) -> f64 {
        self.reach
    }

    /// Aire de la surface, en m².
    pub fn area(&self) -> f64 {
        self.panels.iter().map(|p| p.area).sum()
    }

    /// Vrai si `local`, dans le repère du corps, est dans le corps.
    pub fn covers(&self, local: DVec3) -> bool {
        if local.length_squared() > self.reach * self.reach {
            return false;
        }
        match &self.solid {
            Solid::Parts(parts) => (parts.iter())
                .any(|(p, o, t)| p.signed_distance(t.inverse() * (local - *o)).0 < 0.0),
            Solid::Convex(planes) => planes.iter().all(|(n, d)| n.dot(local) < *d),
        }
    }

    /// Centre et normale sortante de chaque morceau, dans le repère du corps.
    pub fn spots(&self) -> impl Iterator<Item = (DVec3, DVec3)> {
        self.panels.iter().map(|p| (p.center, p.normal))
    }

    /// Distance signée de `local`, dans le repère du corps, à la surface (négative dedans), et
    /// normale sortante au point le plus proche. Pour une forme convexe quelconque, le plus
    /// éloigné des plans : exact devant une face, trop court devant une arête.
    pub fn distance(&self, local: DVec3) -> (f64, DVec3) {
        let far = (f64::INFINITY, DVec3::Z);
        match &self.solid {
            Solid::Parts(parts) => (parts.iter())
                .map(|(primitive, offset, turn)| {
                    let (distance, normal) =
                        primitive.signed_distance(turn.inverse() * (local - *offset));
                    (distance, *turn * normal)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap_or(far),
            Solid::Convex(planes) => (planes.iter())
                .map(|(n, d)| (n.dot(local) - d, *n))
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap_or(far),
        }
    }

    /// Point (m) et force (N) de `pressure` (Pa) sur chaque morceau, dans le monde, pour un
    /// corps placé à `position`. `pressure` reçoit le centre du morceau et sa normale sortante.
    pub fn loads(
        &self,
        position: DVec3,
        orientation: DQuat,
        pressure: impl Fn(DVec3, DVec3) -> f64,
    ) -> Vec<(DVec3, DVec3)> {
        (self.panels.iter())
            .filter_map(|panel| {
                let center = position + orientation * panel.center;
                let normal = orientation * panel.normal;
                let push = pressure(center, normal);
                (push != 0.0).then(|| (center, normal * (-push * panel.area)))
            })
            .collect()
    }

    /// Point (m) et force (N) de la surpression `over` (Pa) de chaque morceau, dans le repère
    /// du gaz, pour un corps placé à `position`.
    pub fn forces(&self, over: &[f64], position: DVec3, orientation: DQuat) -> Vec<(DVec3, DVec3)> {
        (self.panels.iter().zip(over))
            .filter(|(_, over)| **over != 0.0)
            .map(|(panel, over)| {
                (
                    position + orientation * panel.center,
                    orientation * panel.normal * (-over * panel.area),
                )
            })
            .collect()
    }
}

impl Blast {
    /// Écart à la pression du gaz au repos (Pa) devant chaque morceau de `panels`. Nul devant
    /// un morceau sans gaz : posé au sol, collé à un autre solide, ou hors de la boîte.
    pub fn overpressures(&self, panels: &Panels, position: DVec3, orientation: DQuat) -> Vec<f64> {
        (panels.panels.iter())
            .map(|panel| {
                let center = position + orientation * panel.center;
                let normal = orientation * panel.normal;
                (PROBES.iter())
                    .filter_map(|reach| self.cell_at(center + reach * self.side() * normal))
                    .find(|&i| !self.is_solid(i))
                    .map_or(0.0, |i| self.pressure(i) - self.ambient_pressure())
            })
            .collect()
    }
}
