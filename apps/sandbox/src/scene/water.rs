//! Le bassin des scènes `eau` et `lave` : liquide, corps qui y sont plongés, et surface à
//! dessiner.

use std::sync::Arc;

use engine_core::{BodyId, Cuboid, DQuat, DVec3, Shape, Simulation, SimulationError};
use physics_coupling::{CouplingError, Floating, Medium};
use physics_fluids::{Body, Boundary, FluidError, FreeSurfaceFlow, Grid};

use super::{Drawn, GRAVITY, Mesh, Visual};
use crate::mesh::Vertex;

/// Numéro réservé à la surface de l'eau, qui change à chaque image.
pub const WATER_MESH: u64 = u64::MAX - 1;

/// Bassin, en m.
const SIZE: DVec3 = DVec3::new(2.4, 1.6, 1.6);
/// Mailles de 13 cm, et de 10 cm à la précision maximale.
const COARSE: [usize; 3] = [18, 12, 12];
const FINE: [usize; 3] = [24, 16, 16];
/// Épaisseur des vitres, en m.
const GLASS: f64 = 0.04;

/// Contenu du bassin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Liquid {
    /// À 20 °C.
    Water,
    /// Lave basaltique, sans sa chaleur : ni feu, ni refroidissement.
    Lava,
}

impl Liquid {
    /// En kg/m³ et Pa·s ; une lave va de 10 à plus de 1000 Pa·s.
    fn density_and_viscosity(self) -> [f64; 2] {
        match self {
            Self::Water => [998.2, 1.0e-3],
            Self::Lava => [2700.0, 300.0],
        }
    }
}
/// Un pas de la scène avec le liquide : qui a échoué.
pub enum Failure {
    Liquid(CouplingError),
    Simulation(SimulationError),
}

impl From<CouplingError> for Failure {
    fn from(error: CouplingError) -> Self {
        match error {
            CouplingError::Simulation(error) => Self::Simulation(error),
            other => Self::Liquid(other),
        }
    }
}

pub struct Tank {
    floating: Floating,
    liquid: Liquid,
    pub fine: bool,
}

impl Tank {
    /// Un bassin à demi plein, où une colonne de liquide s'effondre au départ.
    pub fn new(liquid: Liquid, fine: bool) -> Self {
        let cells = if fine { FINE } else { COARSE };
        let sides = std::array::from_fn(|a| SIZE[a] / cells[a] as f64);
        let grid = Grid::new(cells, sides, [Boundary::STILL; 3]).expect("grille du bassin");
        let water = grid.fractions(|x| (0.5 - x.z).max((0.6 - x.x).min(1.1 - x.z)));
        let [density, viscosity] = liquid.density_and_viscosity();
        // Si peu de mailles que davantage de fils ralentissent.
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let few = engine_core::Compute::with_threads(threads.saturating_sub(2).clamp(1, 6))
            .unwrap_or_else(|_| engine_core::Compute::serial());
        let flow = FreeSurfaceFlow::new(grid, density, GRAVITY, water, |_| DVec3::ZERO)
            .and_then(|flow| match liquid {
                // La couche freinée est bien plus fine que les mailles : loi de traînée.
                Liquid::Water => flow.with_drag(viscosity),
                Liquid::Lava => flow.with_viscosity(viscosity),
            })
            .and_then(|flow| flow.with_volume_error(1e-6))
            .expect("liquide du bassin")
            .with_compute(few);
        // En direct, le liquide avance un pas sur deux : une fois par image.
        let (passes, stride) = if fine { (3, 1) } else { (2, 2) };
        Self {
            floating: Floating::new(flow)
                .expect("liquide sans corps")
                .with_most_passes(passes)
                .with_stride(stride)
                .at(DVec3::new(-0.5 * SIZE.x, -0.5 * SIZE.y, 0.0)),
            liquid,
            fine,
        }
    }

    pub fn liquid(&self) -> Liquid {
        self.liquid
    }
    /// Les quatre vitres : centre et demi-côtés.
    pub fn walls() -> [(DVec3, DVec3); 4] {
        let (half, thick) = (0.5 * SIZE, 0.5 * GLASS);
        let side = |sign: f64| {
            (
                DVec3::new(sign * (half.x + thick), 0.0, half.z),
                DVec3::new(thick, half.y + GLASS, half.z),
            )
        };
        let front = |sign: f64| {
            (
                DVec3::new(0.0, sign * (half.y + thick), half.z),
                DVec3::new(half.x, thick, half.z),
            )
        };
        [side(-1.0), side(1.0), front(-1.0), front(1.0)]
    }

    /// Avance le liquide et la simulation, que `step` fait avancer.
    pub fn step<T>(
        &mut self,
        simulation: &mut Simulation,
        step: impl FnOnce(&mut Simulation) -> Result<T, SimulationError>,
    ) -> Result<T, Failure> {
        self.floating
            .advance_by(simulation, |s| step(s).map_err(Failure::Simulation))
    }

    /// Plonge les corps de `candidates` qui sont au bassin ou près de lui, et oublie
    /// les autres. Le liquide ne voit que les boules, capsules, cylindres, pavés et
    /// leurs assemblages.
    pub fn follow(&mut self, simulation: &Simulation, candidates: &[BodyId]) {
        let origin = self.floating.origin();
        let area = (origin, origin + SIZE);
        follow(&mut self.floating, simulation, candidates, area, Ok);
    }

    /// Les vitres et la surface de l'eau, puis le maillage de celle-ci.
    pub fn drawn(&self) -> (Vec<Drawn>, Arc<[Vertex]>) {
        let look = |mesh, scale, color, opacity| Visual {
            mesh,
            scale,
            color,
            opacity,
            material: None,
        };
        let still = |position, visual| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual,
        };
        let mut drawn: Vec<Drawn> = Self::walls()
            .into_iter()
            .map(|(center, half)| still(center, look(Mesh::Cube, half, [0.8, 0.9, 0.95], 0.12)))
            .collect();
        let (color, opacity) = match self.liquid {
            Liquid::Water => ([0.10, 0.38, 0.62], 0.6),
            Liquid::Lava => ([0.85, 0.22, 0.04], 1.0),
        };
        let water = look(Mesh::Fragment(WATER_MESH), DVec3::ONE, color, opacity);
        drawn.push(still(self.floating.origin(), water));
        let flow = self.floating.flow();
        (drawn, surface(flow.grid(), flow.fraction()).into())
    }

    /// Volume d'eau, en m³.
    #[cfg(test)]
    pub fn volume(&self) -> f64 {
        self.floating.flow().volume()
    }

    /// Plus grande vitesse dans le liquide, en m/s.
    #[cfg(test)]
    pub fn fastest(&self) -> f64 {
        let flow = self.floating.flow();
        (0..3)
            .flat_map(|a| flow.velocity(a).iter().zip(flow.fraction()))
            .filter(|(_, wet)| **wet > 0.9)
            .fold(0.0, |most, (u, _)| u.abs().max(most))
    }

    #[cfg(test)]
    pub fn count(&self) -> usize {
        self.floating.bodies().len()
    }
}

/// Plonge les corps de `candidates` dont la boîte touche `area`, et oublie les autres ;
/// `prepare` complète ceux qui entrent.
pub fn follow<F: Medium>(
    floating: &mut Floating<F>,
    simulation: &Simulation,
    candidates: &[BodyId],
    area: (DVec3, DVec3),
    prepare: impl Fn(Body) -> Result<Body, FluidError>,
) {
    let gone: Vec<BodyId> = (floating.bodies().iter().copied())
        .filter(|id| !candidates.contains(id) || !reaches(area, simulation, *id))
        .collect();
    for id in gone {
        floating.detach(id);
    }
    for &id in candidates {
        if !floating.bodies().contains(&id) && reaches(area, simulation, id) {
            // Refusé : une forme que le fluide ne connaît pas.
            let _ = floating.attach_as(simulation, id, &prepare);
        }
    }
}

/// Vrai si la boîte du corps touche `area`.
fn reaches(area: (DVec3, DVec3), simulation: &Simulation, id: BodyId) -> bool {
    let (Some(particle), Some(shape)) = (simulation.body(id), simulation.shape(id)) else {
        return false;
    };
    let turn = simulation
        .rotation(id)
        .map_or(DQuat::IDENTITY, |r| r.orientation);
    let (low, high) = super::bounds(&*shape, particle.position().0, turn);
    low.cmplt(area.1).all() && high.cmpgt(area.0).all()
}

/// Collision des vitres.
pub fn pane(half: DVec3) -> Result<Arc<dyn Shape>, SimulationError> {
    Ok(Arc::new(Cuboid::new(half)?))
}

/// Triangles de la surface où la part de liquide vaut un demi, fermée par les
/// parois (« surface nets » : un sommet par groupe de 2 × 2 × 2 mailles traversé,
/// à la moyenne des coupures de ses arêtes).
fn surface(grid: &Grid, fraction: &[f64]) -> Vec<Vertex> {
    let n = grid.cells();
    let h = grid.spacing();
    // Une couche de plus de chaque côté, qui place la coupure sur la paroi.
    let sample = |at: [usize; 3]| {
        let inner = std::array::from_fn(|a| at[a].clamp(1, n[a]) - 1);
        let value = grid.index(inner).map_or(0.0, |i| fraction[i]);
        let outside = (0..3).any(|a| at[a] == 0 || at[a] == n[a] + 1);
        if outside {
            (1.0 - value).min(0.5)
        } else {
            value
        }
    };
    let shape = n.map(|n| n + 2);
    let rank = |at: [usize; 3]| at[0] + shape[0] * (at[1] + shape[1] * at[2]);
    let each = |to: [usize; 3]| {
        (0..to[2])
            .flat_map(move |z| (0..to[1]).flat_map(move |y| (0..to[0]).map(move |x| [x, y, z])))
    };
    let values: Vec<f64> = each(shape).map(sample).collect();
    let is_wet = |at| values[rank(at)] > 0.5;
    let mut points: Vec<Option<[DVec3; 2]>> = vec![None; values.len()];
    for at in each(n.map(|n| n + 1)) {
        let corner = |k: usize| std::array::from_fn(|a| at[a] + (k >> a & 1));
        let (mut sum, mut count, mut slope) = (DVec3::ZERO, 0.0, DVec3::ZERO);
        for k in 0..8 {
            for a in (0..3).filter(|a| k >> a & 1 == 0) {
                let (from, to) = (values[rank(corner(k))], values[rank(corner(k | 1 << a))]);
                slope[a] += to - from;
                if (from > 0.5) != (to > 0.5) {
                    let mut cut = DVec3::from_array(corner(k).map(|c: usize| c as f64));
                    cut[a] += (0.5 - from) / (to - from);
                    sum += cut;
                    count += 1.0;
                }
            }
        }
        if count > 0.0 {
            let mut point = (sum / count - 0.5) * h;
            for a in 0..3 {
                if at[a] == 0 {
                    point[a] = 0.0;
                } else if at[a] == n[a] {
                    point[a] = n[a] as f64 * h[a];
                }
            }
            points[rank(at)] = Some([point, (-slope / h).normalize_or_zero()]);
        }
    }
    let mut out = Vec::new();
    for at in each(n.map(|n| n + 1)) {
        for a in 0..3 {
            let mut next = at;
            next[a] += 1;
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            if is_wet(at) == is_wet(next) || at[b] == 0 || at[c] == 0 {
                continue;
            }
            let around = [(1, 1), (0, 1), (0, 0), (1, 0)].map(|(i, j)| {
                let mut cube = at;
                cube[b] -= i;
                cube[c] -= j;
                points[rank(cube)]
            });
            let [Some(p), Some(q), Some(r), Some(s)] = around else {
                continue;
            };
            let on_wall = at[a] == 0 || next[a] == n[a] + 1;
            let mut face = DVec3::ZERO;
            face[a] = if is_wet(at) { 1.0 } else { -1.0 };
            let quad = if is_wet(at) {
                [p, q, r, s]
            } else {
                [p, s, r, q]
            };
            for k in [0, 1, 2, 0, 2, 3] {
                let [x, slope] = quad[k];
                let normal = if on_wall { face } else { slope };
                out.push([x.x, x.y, x.z, normal.x, normal.y, normal.z].map(|v| v as f32));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(v: &Vertex) -> DVec3 {
        DVec3::new(v[0].into(), v[1].into(), v[2].into())
    }

    #[test]
    fn the_surface_encloses_the_water() {
        let grid = Grid::new([16, 12, 20], [0.05; 3], [Boundary::STILL; 3]).unwrap();
        let ball = |x: DVec3| 0.2 - (x - DVec3::new(0.4, 0.3, 0.7)).length();
        let water = grid.fractions(|x| (0.3 - x.z).max(ball(x)));
        let triangles = surface(&grid, &water);
        assert!(!triangles.is_empty() && triangles.len().is_multiple_of(3));
        // Surface fermée, tournée vers l'extérieur : son flux mesure le volume.
        let (mut volume, mut area) = (0.0, DVec3::ZERO);
        for t in triangles.chunks(3) {
            let [a, b, c] = [point(&t[0]), point(&t[1]), point(&t[2])];
            volume += a.dot(b.cross(c)) / 6.0;
            area += (b - a).cross(c - a);
            for v in t {
                let x = point(v);
                assert!(
                    x.cmpge(DVec3::ZERO).all() && x.cmple(DVec3::new(0.8, 0.6, 1.0) + 1e-6).all()
                );
            }
        }
        let expected: f64 = water.iter().sum::<f64>() * grid.cell_volume();
        assert!(
            (volume / expected - 1.0).abs() < 0.05,
            "{volume}, {expected}"
        );
        assert!(area.length() < 1e-6, "{area}");
    }
}
