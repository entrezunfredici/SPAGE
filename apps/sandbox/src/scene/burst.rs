//! Une explosion, dans toutes les scènes : nuage d'essence mêlé d'air, ou métal alcalin dans
//! l'eau. L'onde de choc est calculée autour des pièces et les pousse. Voir
//! `.agents/knowledge/physics/fluid-dynamics/blast-waves.md`.

use engine_core::{DQuat, DVec3, Shape};
use physics_chemistry::{Held, Mixture, Species};
use physics_fluids::{Blast, Edge, FluidError, Panels};
use physics_structures::PartId;

use super::{Drawn, Mesh, TIME_STEP, Visual, compute};

/// Essence du nuage, en kg.
const FUEL: f64 = 0.25;
/// Boîte d'air d'un souffle : mailles, et leur côté en m. Une pièce plus petite qu'une maille
/// n'est presque pas poussée.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Extent {
    pub cells: [usize; 3],
    pub side: f64,
}

impl Extent {
    /// Pour le nuage d'essence.
    pub const LARGE: Self = Self {
        cells: [24, 24, 13],
        side: 0.25,
    };

    fn size(self) -> DVec3 {
        DVec3::from_array(self.cells.map(|n| n as f64 * self.side))
    }
}
/// Air à 20 °C : kg/m³, Pa, K, et rapport des chaleurs massiques.
const DENSITY: f64 = 1.204;
const PRESSURE: f64 = 101_325.0;
const ROOM: f64 = 293.15;
const INDEX: f64 = 1.4;
/// La pression est relevée tant de fois par pas de la scène, soit toutes les 0,35 ms : le
/// choc ne dure qu'une milliseconde.
const PARTS: u32 = 24;
/// Le souffle est suivi pendant tant de pas de la scène au plus : ensuite, il a quitté la
/// boîte.
const STEPS: u32 = 3;
/// Durée du dessin, en s.
const SHOWN: f64 = 1.6;

/// Rayon (m) et énergie (J) du nuage. L'énergie est celle qui porte l'air de la boîte à la
/// pression de la combustion en vase clos.
pub fn cloud() -> (f64, f64) {
    static CLOUD: std::sync::OnceLock<(f64, f64)> = std::sync::OnceLock::new();
    *CLOUD.get_or_init(stoichiometric)
}

fn stoichiometric() -> (f64, f64) {
    let mixture = Mixture::with_air(Species::isooctane(), 1.0).expect("essence et air");
    let (_, pressure, _) =
        (mixture.burn(ROOM, PRESSURE, Held::Volume)).expect("combustion de l'essence");
    let volume =
        FUEL / (mixture.mass() / mixture.moles()) * fuel_ratio(&mixture) * 8.314_462_6 * ROOM
            / PRESSURE;
    let radius = (3.0 * volume / (4.0 * std::f64::consts::PI)).cbrt();
    (radius, (pressure - PRESSURE) * volume / (INDEX - 1.0))
}

/// Masse du mélange par masse d'essence.
fn fuel_ratio(mixture: &Mixture) -> f64 {
    let fuel = Species::isooctane();
    mixture.mass() / (mixture.moles() * mixture.share(fuel) * fuel.molar_mass())
}

/// Surface d'une forme : par ses dimensions, sinon par les points extrêmes de l'enveloppe
/// convexe dans des directions bien réparties.
pub fn panels(shape: &dyn Shape) -> Panels {
    Panels::new(shape).unwrap_or_else(|| {
        let mut points: Vec<DVec3> = Vec::new();
        let count = 200;
        for k in 0..count {
            let z = 1.0 - (2.0 * f64::from(k) + 1.0) / f64::from(count);
            let turn = 2.399_963_229_728_653 * f64::from(k);
            let around = (1.0 - z * z).sqrt();
            let toward = DVec3::new(around * turn.cos(), around * turn.sin(), z);
            if let Some(x) = shape.support(toward)
                && points.iter().all(|p| p.distance(x) > 1e-4)
            {
                points.push(x);
            }
        }
        Panels::convex(&points)
    })
}

/// Une pièce dans le souffle.
pub struct Target {
    pub id: PartId,
    pub panels: Panels,
    pub position: DVec3,
    pub orientation: DQuat,
}

pub struct Burst {
    blast: Option<Blast>,
    /// Coin bas de la boîte.
    origin: DVec3,
    center: DVec3,
    radius: f64,
    extent: Extent,
    steps: u32,
    age: f64,
    /// Plus forte surpression sur une pièce, en Pa.
    strongest: f64,
}

impl Burst {
    /// Gaz sous pression de rayon `radius` (m) et d'énergie `energy` (J), centré en `center`,
    /// au-dessus du sol. Les pièces de `targets` l'arrêtent.
    pub fn new(
        center: DVec3,
        (radius, energy): (f64, f64),
        extent: Extent,
        targets: &[Target],
    ) -> Result<Self, FluidError> {
        let mut origin = center - 0.5 * extent.size();
        // Près du sol, la boîte s'y pose et l'onde s'y réfléchit.
        let mut edges = [[Edge::Open; 2]; 3];
        if origin.z <= 0.0 {
            origin.z = 0.0;
            edges[2][0] = Edge::Wall;
        }
        let mut blast = Blast::new(extent.cells, extent.side, edges, DENSITY, PRESSURE, INDEX)?
            .with_compute(compute());
        obstruct(&mut blast, origin, targets);
        blast.release(center - origin, radius, energy)?;
        Ok(Self {
            blast: Some(blast),
            origin,
            center,
            radius,
            extent,
            steps: 0,
            age: 0.0,
            strongest: 0.0,
        })
    }

    /// Vrai tant que le souffle pousse les pièces.
    pub fn is_blowing(&self) -> bool {
        self.blast.is_some()
    }

    pub fn is_over(&self) -> bool {
        self.age > SHOWN
    }

    pub fn strongest(&self) -> f64 {
        self.strongest
    }

    /// Avance le souffle d'un pas de la scène ; rend le point d'appui et la force moyenne
    /// (N) sur chaque morceau de surface.
    pub fn blow(&mut self, targets: &[Target]) -> Result<Vec<(PartId, DVec3, DVec3)>, FluidError> {
        let Some(blast) = &mut self.blast else {
            return Ok(Vec::new());
        };
        if self.steps > 0 {
            obstruct(blast, self.origin, targets);
        }
        let mut means: Vec<Vec<f64>> = vec![Vec::new(); targets.len()];
        for _ in 0..PARTS {
            blast.advance(TIME_STEP / f64::from(PARTS))?;
            for (mean, target) in means.iter_mut().zip(targets) {
                let place = target.position - self.origin;
                let over = blast.overpressures(&target.panels, place, target.orientation);
                mean.resize(over.len(), 0.0);
                for (mean, over) in mean.iter_mut().zip(over) {
                    *mean += over / f64::from(PARTS);
                    self.strongest = self.strongest.max(over);
                }
            }
        }
        self.steps += 1;
        if self.steps >= STEPS {
            self.blast = None;
        }
        Ok(targets
            .iter()
            .zip(&means)
            .flat_map(|(target, mean)| {
                (target
                    .panels
                    .forces(mean, target.position, target.orientation))
                .into_iter()
                .map(|(point, force)| (target.id, point, force))
            })
            .collect())
    }

    /// Fait vieillir le dessin.
    pub fn fade(&mut self) {
        self.age += TIME_STEP;
    }

    /// Boule de feu puis fumée : un dessin, à la taille des gaz brûlés détendus.
    pub fn drawn(&self) -> Vec<Drawn> {
        let grown = 1.0 - (-self.age / 0.04).exp();
        let reach = self.radius * (0.6 + 1.2 * grown);
        let hot = (1.0 - self.age / 0.45).max(0.0) as f32;
        let fading = (1.0 - self.age / SHOWN).max(0.0) as f32;
        (0..46)
            .map(|k| {
                let part = |ratio: f64| (f64::from(k + 1) * ratio).fract();
                let z = 2.0 * part(2f64.sqrt()) - 1.0;
                let turn = std::f64::consts::TAU * part(3f64.sqrt());
                let far = reach * part(5f64.sqrt()).cbrt();
                let around = (1.0 - z * z).sqrt();
                let mut x = self.center
                    + far * DVec3::new(around * turn.cos(), around * turn.sin(), z)
                    + DVec3::Z * 0.8 * self.age;
                let half = 0.26 * reach * (1.0 + 0.5 * self.age);
                x.z = x.z.max(half);
                let blaze = [1.0, 0.45 + 0.4 * hot, 0.10 + 0.4 * hot];
                let smoke = [0.12, 0.11, 0.11];
                Drawn {
                    position: x,
                    orientation: DQuat::IDENTITY,
                    visual: Visual {
                        mesh: Mesh::Puff,
                        scale: DVec3::splat(half),
                        color: std::array::from_fn(|c| smoke[c] + hot * (blaze[c] - smoke[c])),
                        opacity: 0.55 * fading,
                        material: None,
                    },
                }
            })
            .collect()
    }

    /// Vrai si une pièce comprise entre les coins `low` et `high` est à portée du souffle.
    pub fn reaches(center: DVec3, extent: Extent, (low, high): (DVec3, DVec3)) -> bool {
        let far = 0.5 * extent.size() + 1.0;
        low.cmple(center + far).all() && high.cmpge(center - far).all()
    }

    pub fn center(&self) -> DVec3 {
        self.center
    }

    pub fn extent(&self) -> Extent {
        self.extent
    }

    /// Rayon du nuage, en m.
    pub fn radius(&self) -> f64 {
        self.radius
    }
}

/// Ferme au gaz les mailles des pièces. Une pièce plus mince qu'une maille en ferme quand
/// même une épaisseur : sinon l'onde passerait au travers et pousserait autant des deux côtés.
fn obstruct(blast: &mut Blast, origin: DVec3, targets: &[Target]) {
    let half = 0.5 * blast.side();
    let margins: Vec<f64> = (targets.iter())
        .map(|target| (half + target.panels.distance(DVec3::ZERO).0).max(0.0))
        .collect();
    blast.set_solid(|x| {
        targets.iter().zip(&margins).any(|(target, &margin)| {
            let local = x + origin - target.position;
            if local.length() >= target.panels.reach() + margin {
                return false;
            }
            let local = target.orientation.inverse() * local;
            if margin == 0.0 {
                target.panels.covers(local)
            } else {
                target.panels.distance(local).0 < margin
            }
        })
    });
}
