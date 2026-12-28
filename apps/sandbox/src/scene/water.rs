//! Le bassin des scènes `eau`, `lave`, `fonte`, `ebullition` et `petrole` : liquide, corps qui
//! y sont plongés, eau qu'on y verse, et surface à dessiner.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine_core::{BodyId, Cuboid, DQuat, DVec3, Shape, Simulation, SimulationError};
use physics_coupling::{CouplingError, Floating, Medium};
use physics_fluids::{
    Body, Boundary, FluidError, FreeSurfaceFlow, Grid, LiquidHeat, Quench, ThermalWall,
};
use physics_thermal::{Melting, Substance};

use super::{Drawn, GRAVITY, Mesh, TIME_STEP, Visual};
use crate::mesh::Vertex;

/// Numéro réservé à la surface du liquide, qui change à chaque image. Les bandes de
/// couleur de la lave prennent les suivants, en descendant.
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
    /// Lave basaltique à 1140 °C, qui refroidit et durcit.
    Lava,
    /// Aluminium liquide, où fondent les pièces d'aluminium.
    Aluminium,
    /// Eau presque bouillante, sur un fond chauffant.
    Boiling,
    /// Pétrole brut qui flotte sur de l'eau, à 20 °C.
    Oil,
}

/// Basalte du lac d'Alae : fusion de 980 à 1160 °C, J/(kg·K), J/kg, W/(m·K), et
/// température d'éruption (K). Voir `melting-liquid.md`.
const BASALT_MELTS: [f64; 2] = [1253.15, 1433.15];
const BASALT_CAPACITY: f64 = 1142.0;
const BASALT_LATENT: f64 = 377e3;
const BASALT_CONDUCTIVITY: f64 = 1.9;
const ERUPTION: f64 = 1413.15;
/// Air au-dessus de la lave (K), émissivité, et échange avec lui en W/(m²·K).
const ROOM: f64 = 293.15;
const EMISSIVITY: f64 = 0.9;
const EXCHANGE: f64 = 10.0;
/// La chaleur de la lave passe tant de fois plus vite qu'en vrai : une couche de 13 cm
/// mettrait plus d'une heure à durcir.
pub const HASTE: f64 = 300.0;
/// Aluminium liquide : kg/m³ (Assael 2006), W/(m·K) (loi de Wiedemann-Franz et résistivité
/// de Desai 1984), dilatation (1/K), et température au départ (K).
const ALUMINIUM: f64 = 2377.0;
const ALUMINIUM_CONDUCTIVITY: f64 = 95.0;
const ALUMINIUM_EXPANSION: f64 = 1.3e-4;
const POURED: f64 = 1150.0;
/// La chaleur du métal passe tant de fois plus vite qu'en vrai : un bloc de 30 cm
/// mettrait une dizaine de minutes à fondre.
const FOUNDRY_HASTE: f64 = 30.0;
/// Eau à 100 °C : kg/m³, Pa·s, W/(m·K), tension de surface (N/m), dilatation (1/K).
const HOT_WATER: f64 = 958.4;
const HOT_WATER_VISCOSITY: f64 = 2.8e-4;
const HOT_WATER_CONDUCTIVITY: f64 = 0.68;
const HOT_WATER_TENSION: f64 = 0.0589;
const HOT_WATER_EXPANSION: f64 = 7.5e-4;
const ATMOSPHERE: f64 = 101_325.0;
/// Chaleur donnée par le fond, en kW/m² : pas d'une flèche, et plus forte. L'eau qui bout
/// quitterait le fond au-delà d'environ 1000 kW/m².
const POWER_STEP: i32 = 20;
const MOST_POWER: i32 = 200;
/// Bulles dessinées au plus, et leur rayon (m). Chacune en représente beaucoup.
const BUBBLES: usize = 90;
const BUBBLE: f64 = 0.03;
/// Chaleur massique des pièces, en J/(kg·K) : ordre de grandeur des matériaux courants.
const SOLID: f64 = 1000.0;
/// Hauteur de l'eau sous le pétrole et du tout, en m.
const OIL_LAYER: [f64; 2] = [0.45, 0.72];
/// Montée des gouttes de pétrole dans l'eau, en m/s : quelques millimètres de diamètre,
/// ordre de grandeur.
const OIL_RISE: f64 = 0.1;
/// Chaleur que prend l'eau versée à 20 °C pour partir en vapeur, en J/kg.
const STEAMING: f64 = 80.0 * 4186.0 + 2.257e6;

/// Pièce chauffée avant d'être plongée.
#[derive(Debug, Clone, Copy)]
pub struct Hot {
    pub name: &'static str,
    /// En K.
    pub temperature: f64,
    /// En J/(kg·K).
    pub capacity: f64,
    /// En W/(m·K).
    pub conductivity: f64,
}
/// Bandes de couleur de la lave : température la plus basse (K) et couleur.
const GLOW: [(f64, [f32; 3]); 7] = [
    (0.0, [0.07, 0.06, 0.06]),
    (800.0, [0.16, 0.05, 0.04]),
    (950.0, [0.32, 0.05, 0.03]),
    (1080.0, [0.52, 0.09, 0.03]),
    (1200.0, [0.72, 0.16, 0.03]),
    (1300.0, [0.88, 0.28, 0.04]),
    (1380.0, [0.98, 0.45, 0.08]),
];

/// Couleur d'une matière qui rougeoie à `t` (K) ; `None` si elle est trop froide.
pub fn glow(t: f64) -> Option<[f32; 3]> {
    let (_, color) = GLOW[1..].iter().rfind(|(from, _)| t >= *from)?;
    Some(*color)
}

/// Profondeur où se referme chaque bande de la lave, en m.
const SKIN: f64 = 0.08;

/// Viscosité de la lave (Pa·s) selon la part de liquide : 100 fondue, 10⁶ figée, bien
/// moins que la vraie roche mais assez pour ne plus bouger à l'écran.
fn stiffening(_: f64, liquid: f64) -> f64 {
    100.0 * 1e4f64.powf(1.0 - liquid)
}

fn lava_heat() -> Result<LiquidHeat, FluidError> {
    let basalt =
        Melting::new(BASALT_MELTS, [BASALT_CAPACITY; 2], BASALT_LATENT).expect("fusion du basalte");
    LiquidHeat::new(basalt, BASALT_CONDUCTIVITY)?
        .with_air(ROOM, EMISSIVITY, EXCHANGE)?
        .with_viscosity(stiffening)
        .with_haste(HASTE)
}

fn metal_heat() -> Result<LiquidHeat, FluidError> {
    LiquidHeat::new(aluminium(), ALUMINIUM_CONDUCTIVITY)?
        .with_expansion(ALUMINIUM_EXPANSION, POURED)?
        .with_haste(FOUNDRY_HASTE)
}

fn aluminium() -> Melting {
    (Substance::aluminium().melting(ATMOSPHERE)).expect("fusion de l'aluminium")
}

fn water_heat() -> Result<LiquidHeat, FluidError> {
    let water = Substance::water();
    let melting = water.melting(ATMOSPHERE).expect("fusion de l'eau");
    let steam = water.vaporization(ATMOSPHERE).expect("ébullition de l'eau");
    let quench = Quench::water(ATMOSPHERE, GRAVITY.length()).expect("trempe dans l'eau");
    LiquidHeat::new(melting, HOT_WATER_CONDUCTIVITY)?
        .with_boiling(steam, HOT_WATER_TENSION)?
        .with_expansion(HOT_WATER_EXPANSION, steam.temperature(ATMOSPHERE))
        .map(|heat| heat.with_quench(quench))
}

/// Température (K) où l'eau bout à la surface du bassin.
fn boiling_point() -> f64 {
    let steam = Substance::water().vaporization(ATMOSPHERE);
    steam.map_or(373.15, |steam| steam.temperature(ATMOSPHERE))
}

impl Liquid {
    /// En kg/m³.
    fn density(self) -> f64 {
        match self {
            Self::Water | Self::Oil => 998.2,
            Self::Lava => 2700.0,
            Self::Aluminium => ALUMINIUM,
            Self::Boiling => HOT_WATER,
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

/// Maillage et son numéro.
type Numbered = (u64, Arc<[Vertex]>);

pub struct Tank {
    floating: Floating,
    liquid: Liquid,
    /// Chaleur donnée par le fond, en kW/m².
    power: i32,
    /// Bulles dessinées, dans le repère de la grille, et bulles nées depuis le départ.
    bubbles: Vec<DVec3>,
    born: u32,
    /// Pièces chauffées. Hors de l'eau, elles gardent leur température.
    hot: BTreeMap<BodyId, Hot>,
    pub fine: bool,
    /// Eau versée partie en vapeur, en kg.
    steamed: f64,
}

impl Tank {
    /// Un bassin à demi plein, où une colonne de liquide s'effondre au départ.
    pub fn new(liquid: Liquid, fine: bool) -> Self {
        let cells = if fine { FINE } else { COARSE };
        let sides = std::array::from_fn(|a| SIZE[a] / cells[a] as f64);
        let grid = Grid::new(cells, sides, [Boundary::STILL; 3]).expect("grille du bassin");
        let water = grid.fractions(|x| match liquid {
            Liquid::Water | Liquid::Lava => (0.5 - x.z).max((0.6 - x.x).min(1.1 - x.z)),
            // La chaleur est à regarder, pas la vague.
            Liquid::Aluminium | Liquid::Boiling => 0.7 - x.z,
            Liquid::Oil => OIL_LAYER[1] - x.z,
        });
        // Si peu de mailles que davantage de fils ralentissent.
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let few = engine_core::Compute::with_threads(threads.saturating_sub(2).clamp(1, 6))
            .unwrap_or_else(|_| engine_core::Compute::serial());
        // La lave, bien plus lente à résoudre, se contente de moins.
        let precision = match liquid {
            Liquid::Lava => 1e-4,
            _ => 1e-6,
        };
        let flow = FreeSurfaceFlow::new(grid, liquid.density(), GRAVITY, water, |_| DVec3::ZERO)
            .and_then(|flow| match liquid {
                // La couche freinée est bien plus fine que les mailles : loi de traînée.
                Liquid::Water => flow.with_drag(1.0e-3),
                Liquid::Oil => (flow.with_drag(1.0e-3)?).with_light_liquid(
                    super::fire::CRUDE_DENSITY,
                    OIL_RISE,
                    |x| ((x.z - OIL_LAYER[0]) / sides[2] + 0.5).clamp(0.0, 1.0),
                ),
                Liquid::Lava => flow.with_heat(lava_heat()?, |_| ERUPTION),
                Liquid::Aluminium => (flow.with_drag(1.2e-3)?).with_heat(metal_heat()?, |_| POURED),
                Liquid::Boiling => (flow.with_drag(HOT_WATER_VISCOSITY)?)
                    .with_heat(water_heat()?, |_| boiling_point() + 0.25),
            })
            .and_then(|flow| flow.with_volume_error(precision))
            .expect("liquide du bassin")
            .with_compute(few);
        // En direct, le liquide avance un pas sur deux : une fois par image. La lave, lente,
        // se contente d'un sur trois, et corrige au pas suivant ses corps en appui.
        let (passes, stride) = match liquid {
            _ if fine => (3, 1),
            Liquid::Lava => (1, 3),
            _ => (2, 2),
        };
        let mut tank = Self {
            floating: Floating::new(flow)
                .expect("liquide sans corps")
                .with_most_passes(passes)
                .with_stride(stride)
                .at(DVec3::new(-0.5 * SIZE.x, -0.5 * SIZE.y, 0.0)),
            liquid,
            power: 0,
            bubbles: Vec::new(),
            born: 0,
            hot: BTreeMap::new(),
            steamed: 0.0,
            fine,
        };
        if liquid == Liquid::Boiling {
            tank.heat(5);
        }
        tank
    }

    /// Chauffe le fond de `steps` crans de plus ; sans effet sur l'eau froide et la lave.
    pub fn heat(&mut self, steps: i32) {
        if matches!(self.liquid, Liquid::Aluminium | Liquid::Boiling) {
            self.power = (self.power + POWER_STEP * steps).clamp(0, MOST_POWER);
            let flux = ThermalWall::Flux(1e3 * f64::from(self.power));
            self.floating.flow_mut().set_thermal_wall(2, false, flux);
        }
    }

    /// Chauffe une pièce. Sans effet une fois plongée.
    pub fn warm(&mut self, id: BodyId, hot: Hot) {
        self.hot.insert(id, hot);
    }

    /// Pièces chauffées.
    pub fn hot(&self) -> &BTreeMap<BodyId, Hot> {
        &self.hot
    }

    /// Puissance du fond, pour refaire le bassin avec la même.
    pub fn power_steps(&self) -> i32 {
        self.power / POWER_STEP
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
        let result =
            (self.floating).advance_by(simulation, |s| step(s).map_err(Failure::Simulation))?;
        for (id, body) in (self.floating.bodies().iter()).zip(self.floating.flow().bodies()) {
            if let Some(hot) = self.hot.get_mut(id) {
                hot.temperature = body.temperature;
            }
        }
        self.carry_bubbles();
        Ok(result)
    }

    /// Corps qui ont fondu depuis la dernière fois, et la part de leur masse qui reste :
    /// 0 s'ils sont versés dans le liquide. À reporter dans la simulation.
    pub fn melted(&mut self, simulation: &Simulation) -> Vec<(BodyId, f64)> {
        /// Part de masse perdue avant de refaire la forme.
        const LOST: f64 = 0.02;
        if self.liquid != Liquid::Aluminium {
            return Vec::new();
        }
        let gone = self.floating.molten();
        for &id in &gone {
            self.floating.absorb(id);
        }
        let shrunk = self.floating.bodies().iter().filter_map(|&id| {
            let left = self.floating.mass(id)? / simulation.body(id)?.mass().0;
            (left < 1.0 - LOST).then_some((id, left))
        });
        (gone.iter().map(|&id| (id, 0.0))).chain(shrunk).collect()
    }

    /// Fait monter les bulles, et en fait naître là où il y a de la vapeur.
    fn carry_bubbles(&mut self) {
        /// Volume de vapeur montré par une bulle, en m³.
        const SHOWN: f64 = 1.5e-3;
        /// Vitesse (m/s) dans une eau calme, celle du calcul.
        const RISE: f64 = 0.22;
        let flow = self.floating.flow();
        let Some(void) = flow
            .void_fraction()
            .filter(|_| self.liquid == Liquid::Boiling)
        else {
            return;
        };
        let (grid, wet) = (flow.grid(), flow.fraction());
        let (h, cells) = (grid.spacing(), grid.cells());
        let cell = |x: DVec3| {
            let at = std::array::from_fn(|a| ((x[a] / h[a]).max(0.0) as usize).min(cells[a] - 1));
            grid.index(at)
        };
        let velocity = |i: usize| {
            let mean = |a: usize| {
                let beyond = grid.cell_center(i) + DVec3::AXES[a] * h[a];
                let next = if beyond[a] < SIZE[a] {
                    cell(beyond)
                } else {
                    None
                };
                let next = next.map_or(0.0, |j| flow.velocity(a)[j]);
                0.5 * (flow.velocity(a)[i] + next)
            };
            DVec3::new(mean(0), mean(1), mean(2) + RISE)
        };
        let edge = DVec3::splat(BUBBLE);
        self.bubbles.retain_mut(|x| {
            if let Some(i) = cell(*x) {
                *x = (*x + TIME_STEP * velocity(i)).clamp(edge, SIZE - edge);
            }
            // Éclate à la surface, ou se condense.
            cell(*x + DVec3::Z * BUBBLE).is_some_and(|i| wet[i] > 0.5 && void[i] > 1e-6)
        });
        let total: f64 = void.iter().sum();
        let wanted = ((total * grid.cell_volume() / SHOWN) as usize).min(BUBBLES);
        // Une par pas au plus : elles ne naissent pas toutes ensemble.
        if self.bubbles.len() < wanted {
            self.born += 1;
            let spread = |ratio: f64| (f64::from(self.born) * ratio).fract();
            let mut left = spread(5f64.sqrt()) * total;
            let from = void.iter().position(|v| {
                left -= v;
                left < 0.0
            });
            if let Some(i) = from {
                let jitter = DVec3::new(
                    spread(2f64.sqrt()),
                    spread(3f64.sqrt()),
                    spread(7f64.sqrt()),
                );
                let x = grid.cell_center(i) + (jitter - 0.5) * h;
                self.bubbles.push(x.clamp(edge, SIZE - edge));
            }
        }
    }

    /// Plonge les corps de `candidates` qui sont au bassin ou près de lui, et oublie
    /// les autres. Le liquide ne voit que les boules, capsules, cylindres, pavés et
    /// leurs assemblages.
    pub fn follow(
        &mut self,
        simulation: &Simulation,
        candidates: &[BodyId],
        melts: impl Fn(BodyId) -> bool,
    ) {
        let origin = self.floating.origin();
        let area = (origin, origin + SIZE);
        let foundry = self.liquid == Liquid::Aluminium;
        self.hot.retain(|id, _| candidates.contains(id));
        let hot = &self.hot;
        follow(
            &mut self.floating,
            simulation,
            candidates,
            area,
            |id, body| {
                if foundry && melts(id) {
                    return body.with_melting(aluminium(), ROOM);
                }
                if let Some(hot) = hot.get(&id) {
                    let capacity = body.mass() * hot.capacity;
                    return (body.with_heat(capacity, hot.temperature)?)
                        .with_conductivity(hot.conductivity);
                }
                let capacity = body.mass() * SOLID;
                body.with_heat(capacity, ROOM)
            },
        );
    }

    /// Verse au point `x` du monde `volume` (m³) d'eau à 20 °C, de vitesse `v`. Sur la lave ou
    /// le métal, elle part en vapeur et les refroidit. Rend le volume qui n'est pas entré.
    pub fn pour(&mut self, x: DVec3, v: DVec3, volume: f64) -> Result<f64, FluidError> {
        let x = x - self.floating.origin();
        let flow = self.floating.flow_mut();
        if matches!(self.liquid, Liquid::Water | Liquid::Boiling | Liquid::Oil) {
            let entered = flow.add_liquid(x, volume, v, ROOM)?;
            return Ok(volume - entered);
        }
        let density = Liquid::Water.density();
        let needed = density * volume * STEAMING;
        let mut taken = 0.0;
        // Elle s'étale autour du point touché tant que la surface est trop froide.
        let rings = (0..16).flat_map(|k| (0..8).map(move |n| (f64::from(k), f64::from(n))));
        for (k, n) in rings {
            if taken >= needed * (1.0 - 1e-9) {
                break;
            }
            let (sin, cos) = (n * std::f64::consts::FRAC_PI_4).sin_cos();
            let at = x + 0.1 * k * DVec3::new(cos, sin, 0.0);
            taken += flow.draw_heat(at, needed - taken, boiling_point());
        }
        self.steamed += taken / STEAMING;
        Ok((volume - taken / (density * STEAMING)).max(0.0))
    }

    /// Hauteur (m) du liquide à la verticale de `x`, dans le bassin ; 0 s'il n'y en a pas.
    pub fn surface_at(&self, x: DVec3) -> f64 {
        let (flow, local) = (self.floating.flow(), x - self.floating.origin());
        let (grid, h) = (flow.grid(), flow.grid().spacing());
        let n = grid.cells();
        let at = |a: usize| ((local[a] / h[a]).max(0.0) as usize).min(n[a] - 1);
        (0..n[2])
            .rev()
            .filter_map(|k| Some((k, flow.fraction()[grid.index([at(0), at(1), k])?])))
            .find(|(_, wet)| *wet > 0.5)
            .map_or(0.0, |(k, wet)| (k as f64 + wet) * h[2])
    }

    /// Température (K) du liquide au point `x` du monde ; `None` hors du liquide.
    pub fn wet(&self, x: DVec3) -> Option<f64> {
        let (flow, local) = (self.floating.flow(), x - self.floating.origin());
        let grid = flow.grid();
        if local.min_element() < 0.0 {
            return None;
        }
        let cell = std::array::from_fn(|a| (local[a] / grid.spacing()[a]) as usize);
        let i = grid.index(cell)?;
        (flow.fraction()[i] > 0.5).then(|| flow.temperature().map_or(ROOM, |t| t[i]))
    }

    /// Hauteur du liquide au repos, et demi-côtés du bassin, en m.
    pub fn level(&self) -> DVec3 {
        let depth = self.floating.flow().volume() / (SIZE.x * SIZE.y);
        DVec3::new(0.5 * SIZE.x, 0.5 * SIZE.y, depth)
    }

    /// Plus basse et plus haute température de la surface (K) et part figée de la lave ;
    /// `None` pour un autre liquide.
    pub fn cooling(&self) -> Option<[f64; 3]> {
        if self.liquid != Liquid::Lava {
            return None;
        }
        let flow = self.floating.flow();
        let (skin, liquid) = (flow.skin_temperature()?, flow.liquid_share()?);
        let (mut low, mut high, mut solid, mut all) = (f64::INFINITY, 0.0f64, 0.0, 0.0);
        for ((t, share), wet) in skin.iter().zip(liquid).zip(flow.fraction()) {
            if *wet > 0.5 {
                (low, high) = (low.min(*t), high.max(*t));
            }
            solid += wet * (1.0 - share);
            all += wet;
        }
        Some([low, high, solid / all])
    }

    /// Ce que l'écran dit du bassin.
    pub fn lines(&self) -> Vec<String> {
        let flow = self.floating.flow();
        let average = || {
            let (t, wet) = (flow.temperature().unwrap_or_default(), flow.fraction());
            let sum: f64 = t.iter().zip(wet).map(|(t, wet)| t * wet).sum();
            sum / wet.iter().sum::<f64>()
        };
        let power = format!("FOND: {} KW/M2   FLECHES HAUT ET BAS", self.power);
        let hurried =
            |haste: f64| format!("CHALEUR ACCELEREE {haste:.0} FOIS, MOUVEMENT EN TEMPS NORMAL");
        let mut lines = match self.liquid {
            Liquid::Water => Vec::new(),
            Liquid::Oil => vec![format!(
                "PETROLE: {:.0} L SUR {:.0} L D'EAU",
                1e3 * flow.light_volume(),
                1e3 * (flow.volume() - flow.light_volume())
            )],
            Liquid::Lava => {
                let Some([low, high, solid]) = self.cooling() else {
                    return Vec::new();
                };
                let solid = 100.0 * solid;
                vec![
                    format!("LAVE: SURFACE DE {low:.0} A {high:.0} K   FIGEE A {solid:.0}%"),
                    hurried(HASTE),
                ]
            }
            Liquid::Aluminium => vec![
                format!(
                    "ALUMINIUM LIQUIDE: {:.0} K, {:.0} KG   IL FOND A {:.0} K",
                    average(),
                    flow.density() * flow.volume(),
                    aluminium().range()[0]
                ),
                power,
                hurried(FOUNDRY_HASTE),
            ],
            Liquid::Boiling => {
                let void = flow.void_fraction().unwrap_or_default();
                let vapor = void.iter().sum::<f64>() * flow.grid().cell_volume();
                let mut lines = vec![
                    format!(
                        "EAU: {:.1} C   BULLES: {:.0} L   PARTIE EN VAPEUR: {:.2} KG",
                        average() - 273.15,
                        1e3 * vapor,
                        flow.evaporated()
                    ),
                    power,
                ];
                if !self.hot.is_empty() {
                    let each: Vec<String> = (self.hot.values())
                        .map(|hot| format!("{} {:.0} C", hot.name, hot.temperature - 273.15))
                        .collect();
                    lines.push(format!("PIECES CHAUDES: {}", each.join(", ")));
                }
                lines
            }
        };
        if self.steamed > 0.0 {
            lines.push(format!(
                "EAU VERSEE PARTIE EN VAPEUR: {:.1} KG",
                self.steamed
            ));
        }
        lines
    }

    /// Les vitres et la surface du liquide, puis les maillages de celle-ci.
    pub fn drawn(&self) -> (Vec<Drawn>, Vec<Numbered>) {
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
        let flow = self.floating.flow();
        // Seule la lave change de couleur.
        let skin = (flow.skin_temperature()).filter(|_| self.liquid == Liquid::Lava);
        let band = |i: usize| {
            let t = skin.as_ref().map_or(0.0, |t| t[i]);
            GLOW.iter().rposition(|(from, _)| t >= *from).unwrap_or(0)
        };
        let mut meshes = Vec::new();
        // L'eau se traverse du regard : sa surface est déjà fermée, sans revers.
        let thick = skin.is_some().then_some(SKIN);
        let part = |of: &dyn Fn(f64) -> f64| -> Vec<f64> {
            let share = flow.light_share().unwrap_or_default();
            (flow.fraction().iter().zip(share))
                .map(|(wet, share)| wet * of(*share))
                .collect()
        };
        let bands = if self.liquid == Liquid::Oil {
            // L'eau, puis le pétrole.
            [part(&|s| 1.0 - s), part(&|s| s)]
                .iter()
                .flat_map(|wet| surface(flow.grid(), wet, 1, |_| 0, None))
                .collect()
        } else {
            surface(flow.grid(), flow.fraction(), GLOW.len(), band, thick)
        };
        // Une bande vide ne se dessine pas.
        for (rank, triangles) in bands.into_iter().enumerate().filter(|(_, t)| !t.is_empty()) {
            let (color, opacity) = match self.liquid {
                Liquid::Oil if rank > 0 => ([0.05, 0.035, 0.02], 1.0),
                Liquid::Water | Liquid::Oil => ([0.10, 0.38, 0.62], 0.6),
                Liquid::Boiling => ([0.12, 0.42, 0.62], 0.45),
                // Opaque en vrai : on y verrait disparaître les blocs, pas fondre.
                Liquid::Aluminium => ([0.86, 0.55, 0.36], 0.4),
                Liquid::Lava => (GLOW[rank].1, 1.0),
            };
            let number = WATER_MESH - rank as u64;
            let look = look(Mesh::Fragment(number), DVec3::ONE, color, opacity);
            drawn.push(still(self.floating.origin(), look));
            meshes.push((number, triangles.into()));
        }
        let bubble = look(Mesh::Sphere, DVec3::splat(BUBBLE), [0.9, 0.95, 1.0], 0.55);
        let origin = self.floating.origin();
        drawn.extend(self.bubbles.iter().map(|x| still(origin + *x, bubble)));
        (drawn, meshes)
    }

    /// Volume de pétrole, en m³.
    pub fn crude(&self) -> f64 {
        self.floating.flow().light_volume()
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

    /// Vapeur sortie, en kg.
    #[cfg(test)]
    pub fn steam(&self) -> f64 {
        self.floating.flow().evaporated()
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
    prepare: impl Fn(BodyId, Body) -> Result<Body, FluidError>,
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
            let _ = floating.attach_as(simulation, id, |body| prepare(id, body));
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
/// à la moyenne des coupures de ses arêtes). Rangés en `count` bandes, selon la maille de
/// liquide que chaque face borde. Avec `skin`, chaque bande est refermée à cette
/// profondeur (m) : le calcul de la lumière refuse un maillage ouvert.
fn surface(
    grid: &Grid,
    fraction: &[f64],
    count: usize,
    band: impl Fn(usize) -> usize,
    skin: Option<f64>,
) -> Vec<Vec<Vertex>> {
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
    let mut out = vec![Vec::new(); count];
    let mut quads = vec![Vec::new(); count];
    for at in each(n.map(|n| n + 1)) {
        for a in 0..3 {
            let mut next = at;
            next[a] += 1;
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            if is_wet(at) == is_wet(next) || at[b] == 0 || at[c] == 0 {
                continue;
            }
            let mut corners = [(1, 1), (0, 1), (0, 0), (1, 0)].map(|(i, j)| {
                let mut cube = at;
                cube[b] -= i;
                cube[c] -= j;
                rank(cube)
            });
            if !is_wet(at) {
                corners.swap(1, 3);
            }
            let around = corners.map(|k| points[k]);
            let [Some(p), Some(q), Some(r), Some(s)] = around else {
                continue;
            };
            let wet = if is_wet(at) { at } else { next };
            let cell = grid.index(std::array::from_fn(|a| wet[a].clamp(1, n[a]) - 1));
            let band = cell.map_or(0, &band);
            let out = &mut out[band];
            quads[band].push(corners);
            let on_wall = at[a] == 0 || next[a] == n[a] + 1;
            let mut face = DVec3::ZERO;
            face[a] = if is_wet(at) { 1.0 } else { -1.0 };
            let quad = [p, q, r, s];
            for k in [0, 1, 2, 0, 2, 3] {
                let [x, slope] = quad[k];
                let normal = if on_wall { face } else { slope };
                out.push([x.x, x.y, x.z, normal.x, normal.y, normal.z].map(|v| v as f32));
            }
        }
    }
    if let Some(skin) = skin {
        for (out, quads) in out.iter_mut().zip(&quads) {
            close(out, quads, &points, skin);
        }
    }
    out
}

/// Ferme la surface faite des faces `quads` : les bords de chaque morceau d'un seul tenant
/// rejoignent un point, `depth` sous le milieu de ses sommets. Bien moins de triangles qu'un
/// revers complet, cachés derrière une matière opaque.
fn close(out: &mut Vec<Vertex>, quads: &[[usize; 4]], points: &[Option<[DVec3; 2]>], depth: f64) {
    let edges = || {
        quads
            .iter()
            .flat_map(|q| (0..4).map(|k| (q[k], q[(k + 1) % 4])))
    };
    let known: BTreeSet<(usize, usize)> = edges().collect();
    // Morceaux : chaque sommet mène au plus petit de son morceau.
    let mut leads: BTreeMap<usize, usize> = edges().map(|(from, _)| (from, from)).collect();
    fn root(leads: &mut BTreeMap<usize, usize>, mut k: usize) -> usize {
        while leads[&k] != k {
            let next = leads[&leads[&k]];
            leads.insert(k, next);
            k = next;
        }
        k
    }
    for (from, to) in edges() {
        let (a, b) = (root(&mut leads, from), root(&mut leads, to));
        leads.insert(a.max(b), a.min(b));
    }
    let mut middles: BTreeMap<usize, (DVec3, f64)> = BTreeMap::new();
    for k in Vec::from_iter(leads.keys().copied()) {
        let [x, slope] = points[k].unwrap_or_default();
        let (sum, count) = middles.entry(root(&mut leads, k)).or_default();
        *sum += x - depth * slope;
        *count += 1.0;
    }
    for (from, to) in edges().filter(|&(from, to)| !known.contains(&(to, from))) {
        let (sum, count) = middles[&root(&mut leads, from)];
        let place = |k: usize| points[k].unwrap_or_default()[0];
        let corners = [place(to), place(from), sum / count];
        let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        let normal = normal.normalize_or_zero();
        out.extend(
            corners.map(|x| [x.x, x.y, x.z, normal.x, normal.y, normal.z].map(|v| v as f32)),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(v: &Vertex) -> DVec3 {
        DVec3::new(v[0].into(), v[1].into(), v[2].into())
    }

    #[test]
    fn each_band_of_lava_is_closed() {
        let grid = Grid::new([12, 8, 8], [0.1; 3], [Boundary::STILL; 3]).unwrap();
        let lava = grid.fractions(|x| 0.45 + 0.1 * (3.0 * x.x).sin() - x.z);
        let hot = |i: usize| usize::from(grid.cell_center(i).x > 0.55);
        for triangles in surface(&grid, &lava, 2, hot, Some(SKIN)) {
            let (mut volume, mut area) = (0.0, DVec3::ZERO);
            for t in triangles.chunks(3) {
                let [a, b, c] = [point(&t[0]), point(&t[1]), point(&t[2])];
                volume += a.dot(b.cross(c)) / 6.0;
                area += (b - a).cross(c - a);
            }
            assert!(volume > 0.001, "{volume}");
            assert!(area.length() < 1e-5, "{area}");
        }
    }

    #[test]
    fn the_surface_encloses_the_water() {
        let grid = Grid::new([16, 12, 20], [0.05; 3], [Boundary::STILL; 3]).unwrap();
        let ball = |x: DVec3| 0.2 - (x - DVec3::new(0.4, 0.3, 0.7)).length();
        let water = grid.fractions(|x| (0.3 - x.z).max(ball(x)));
        let triangles = surface(&grid, &water, 1, |_| 0, None).remove(0);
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
