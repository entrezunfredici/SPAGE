//! La scène `air` : une vitrine où une plaque chaude fait monter l'air et où un
//! ventilateur le pousse. Il contourne les pièces, les pousse et les réchauffe. Des grains
//! sans masse, portés par l'air, montrent son mouvement et sa température.

use std::collections::VecDeque;

use engine_core::{BodyId, DQuat, DVec3, Simulation, SimulationError};
use physics_coupling::Floating;
use physics_fluids::{Boundary, Flow, Fluid, FluidError, Grid, Heat, ThermalWall};

use super::{Drawn, GRAVITY, Mesh, TIME_STEP, Visual, water::Failure};

/// Vitrine, en m.
pub const SIZE: DVec3 = DVec3::new(1.6, 1.6, 2.4);
const GLASS: f64 = 0.02;
/// Mailles de 13 cm, pour tenir le temps réel, et de 10 cm à la précision maximale.
const COARSE: [usize; 3] = [12, 12, 18];
const FINE: [usize; 3] = [16, 16, 24];
/// Centre de la plaque, son côté (m) et la chaleur qu'elle donne à l'air (W).
const PLATE_AT: DVec3 = DVec3::new(1.1, 0.8, 0.0);
const PLATE: f64 = 0.4;
const POWER: f64 = 600.0;
/// Ventilateur : centre, demi-côtés (m) et poussée sur l'air (N/m³), assez pour un
/// courant d'environ 1 m/s.
const FAN_AT: DVec3 = DVec3::new(0.2, 0.8, 0.3);
const FAN: DVec3 = DVec3::new(0.1, 0.25, 0.2);
const BLOW: f64 = 5.0;
/// Air sec à 20 °C et 1 atm : kg/m³, Pa·s, W/(m·K), J/(kg·K), K, Pa, K.
const DENSITY: f64 = 1.204;
const VISCOSITY: f64 = 1.82e-5;
const CONDUCTIVITY: f64 = 0.0257;
const CAPACITY: f64 = 1005.0;
const ROOM: f64 = 293.15;
const PRESSURE: f64 = 101_325.0;
const SUTHERLAND: f64 = 110.5;
/// Chaleur massique des pièces, en J/(kg·K) : ordre de grandeur des matériaux courants.
const SOLID: f64 = 1000.0;
/// Constante de Smagorinsky (Lilly) et Prandtl turbulent.
const EDDIES: [f64; 2] = [0.17, 1.0 / 3.0];
/// Grains visibles au plus, et pas de la scène entre deux nouveaux.
const GRAINS: usize = 480;
const PERIOD: u64 = 4;
const GRAIN: f64 = 0.045;
/// Échauffement (K) d'un grain dessiné tout à fait rouge.
const HOT: f64 = 15.0;

pub struct Air {
    floating: Floating<Flow>,
    grains: VecDeque<DVec3>,
    steps: u64,
    pub fine: bool,
}

impl Air {
    pub fn new(fine: bool) -> Self {
        Self::build(fine).expect("air de la vitrine")
    }

    fn build(fine: bool) -> Result<Self, FluidError> {
        let cells = if fine { FINE } else { COARSE };
        let sides = std::array::from_fn(|a| SIZE[a] / cells[a] as f64);
        let grid = Grid::new(cells, sides, [Boundary::STILL; 3])?;
        // Vitres et plafond à la température de la pièce, sol isolant.
        let room = ThermalWall::Temperature(ROOM);
        let heat = Heat::new(CONDUCTIVITY, CAPACITY, 1.0 / ROOM, ROOM)?
            .as_gas(PRESSURE)?
            .with_sutherland(SUTHERLAND)?
            .bounded()
            .with_walls(0, room, room)?
            .with_walls(1, room, room)?
            .with_walls(2, ThermalWall::Insulated, room)?;
        let [constant, prandtl] = EDDIES;
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let few = engine_core::Compute::with_threads(threads.saturating_sub(2).clamp(1, 6))
            .unwrap_or_else(|_| engine_core::Compute::serial());
        let mut flow = Flow::new(grid, Fluid::new(DENSITY, VISCOSITY)?, GRAVITY, |_| {
            DVec3::ZERO
        })?
        .with_heat(heat, |_| ROOM)?
        .with_subgrid(constant, prandtl)?
        .with_volume_error(1e-5)?
        .with_compute(few);
        // La chaleur de la plaque va aux mailles qui la touchent.
        let mut power: Vec<f64> = (0..grid.len())
            .map(|i| {
                let x = grid.cell_center(i) - PLATE_AT;
                let over = x.x.abs().max(x.y.abs()) < 0.5 * PLATE && x.z < grid.spacing().z;
                f64::from(u8::from(over))
            })
            .collect();
        let heated = power.iter().sum::<f64>() * grid.cell_volume();
        power.iter_mut().for_each(|p| *p *= POWER / heated);
        flow.set_heat_source(&power)?;
        flow.set_force(|x| {
            let inside = (x - FAN_AT).abs().cmple(FAN).all();
            DVec3::X * if inside { BLOW } else { 0.0 }
        })?;
        // En direct, l'air avance un pas sur deux : une fois par image.
        let (passes, stride) = if fine { (3, 1) } else { (1, 2) };
        Ok(Self {
            floating: Floating::new(flow)
                .expect("air sans corps")
                .with_most_passes(passes)
                .with_stride(stride)
                .at(Self::origin()),
            grains: VecDeque::new(),
            steps: 0,
            fine,
        })
    }

    /// Plonge les pièces de `candidates` qui sont dans la vitrine, et oublie les autres.
    /// L'air ne voit que les boules, capsules, cylindres, pavés et leurs assemblages.
    pub fn follow(&mut self, simulation: &Simulation, candidates: &[BodyId]) {
        let area = (Self::origin(), Self::origin() + SIZE);
        super::water::follow(
            &mut self.floating,
            simulation,
            candidates,
            area,
            |_, body| {
                let capacity = body.mass() * SOLID;
                body.with_heat(capacity, ROOM)
            },
        );
    }

    /// Avance l'air et les grains d'un pas, et la simulation, que `step` fait avancer.
    pub fn step<T>(
        &mut self,
        simulation: &mut Simulation,
        step: impl FnOnce(&mut Simulation) -> Result<T, SimulationError>,
    ) -> Result<T, Failure> {
        let result = self
            .floating
            .advance_by(simulation, |s| step(s).map_err(Failure::Simulation))?;
        self.carry_grains();
        Ok(result)
    }

    fn carry_grains(&mut self) {
        if self.steps.is_multiple_of(PERIOD) {
            // Suite de points bien répartis (Weyl), un grain sur trois devant le
            // ventilateur, les autres sur la plaque.
            let n = (self.steps / PERIOD) as f64;
            let spread = |ratio: f64| 2.0 * (n * ratio).fract() - 1.0;
            let (u, v) = (spread(2f64.sqrt()), spread(3f64.sqrt()));
            self.grains
                .push_back(if (self.steps / PERIOD).is_multiple_of(3) {
                    FAN_AT + DVec3::new(FAN.x, FAN.y * u, FAN.z * v)
                } else {
                    PLATE_AT + DVec3::new(0.5 * PLATE * u, 0.5 * PLATE * v, 0.04)
                });
            if self.grains.len() > GRAINS {
                self.grains.pop_front();
            }
        }
        let edge = DVec3::splat(0.5 * GRAIN);
        let flow = self.floating.flow();
        for x in &mut self.grains {
            let middle = *x + 0.5 * TIME_STEP * flow.velocity_at(*x);
            *x += TIME_STEP * flow.velocity_at(middle);
            *x = x.clamp(edge, SIZE - edge);
        }
        self.steps += 1;
    }

    fn origin() -> DVec3 {
        DVec3::new(-0.5 * SIZE.x, -0.5 * SIZE.y, 0.0)
    }

    /// Vitres : centre et demi-côtés. Le dessus laisse entrer les pièces ; pour l'air, c'est
    /// un couvercle.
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

    /// Vitres, plaque, ventilateur et grains, bleus dans l'air frais et rouges dans l'air chaud.
    pub fn drawn(&self) -> Vec<Drawn> {
        let body = |position, mesh, scale, color, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh,
                scale,
                color,
                opacity,
                material: None,
            },
        };
        let mut drawn: Vec<Drawn> = Self::walls()
            .into_iter()
            .map(|(center, half)| body(center, Mesh::Cube, half, [0.8, 0.9, 0.95], 0.08))
            .collect();
        let plate = DVec3::new(0.5 * PLATE, 0.5 * PLATE, 0.006);
        drawn.push(body(
            Self::origin() + PLATE_AT + DVec3::Z * plate.z,
            Mesh::Cube,
            plate,
            [0.75, 0.16, 0.05],
            1.0,
        ));
        let back = FAN_AT - DVec3::X * FAN.x;
        let grille = DVec3::new(0.02, FAN.y, FAN.z);
        drawn.push(body(
            Self::origin() + back,
            Mesh::Cube,
            grille,
            [0.25, 0.27, 0.30],
            1.0,
        ));
        drawn.extend(self.grains.iter().map(|x| {
            let warmth = ((self.temperature_at(*x) - ROOM) / HOT).clamp(0.0, 1.0) as f32;
            let color = [
                0.15 + 0.8 * warmth,
                0.40 - 0.15 * warmth,
                0.85 - 0.8 * warmth,
            ];
            let half = DVec3::splat(0.5 * GRAIN);
            body(Self::origin() + *x, Mesh::Sphere, half, color, 1.0)
        }));
        drawn
    }

    /// Température de la maille qui contient `x`, en K.
    fn temperature_at(&self, x: DVec3) -> f64 {
        let flow = self.floating.flow();
        let grid = flow.grid();
        let cell = std::array::from_fn(|a| {
            ((x[a] / grid.spacing()[a]).max(0.0) as usize).min(grid.cells()[a] - 1)
        });
        let temperature = flow.temperature();
        grid.index(cell)
            .zip(temperature)
            .map_or(ROOM, |(i, t)| t[i])
    }
}

#[cfg(test)]
impl Air {
    pub fn flow(&self) -> &Flow {
        self.floating.flow()
    }

    /// Hauteur du grain le plus haut, en m.
    pub fn highest_grain(&self) -> f64 {
        self.grains.iter().fold(0.0, |most, x| most.max(x.z))
    }
}
