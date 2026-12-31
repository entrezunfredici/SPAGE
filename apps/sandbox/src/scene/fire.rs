//! Le feu, dans toutes les scènes : une nappe de combustible, des pièces de bois, ou un bloc
//! de lithium, de sodium ou de magnésium brûlent
//! dans une boîte d'air ouverte. L'air et les flammes contournent les pièces, sans les
//! pousser. Voir `.agents/knowledge/physics/chemistry/fire.md`.

use crate::creations;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;

use engine_core::{DQuat, DVec3, Shape};
use physics_chemistry::{MetalFire, Reaction, Species};
use physics_fluids::{
    Body, Boundary, Combustion, Flow, Fluid, FluidError, Grid, Heat, ThermalWall,
};
use physics_structures::{Family, Material, PartId};
use physics_thermal::{Skin, Surroundings};

use super::{Drawn, GRAVITY, Mesh, TIME_STEP, Visual, water::glow};
use crate::ray::Hitbox;

/// Boîte d'air : mailles, et côté d'une maille (m) pour un feu ordinaire et pour le bassin
/// de pétrole.
const CELLS: [usize; 3] = [10, 10, 16];
const SMALL: f64 = 0.3;
const LARGE: f64 = 0.48;
/// Part du gaz remplacée chaque seconde au bord de la boîte.
const DRAFT: f64 = 10.0;
/// Le feu avance une fois tous les tant de pas de la scène.
const STRIDE: u64 = 4;
/// Air sec à 20 °C et 1 atm : kg/m³, Pa·s, W/(m·K), J/(kg·K), K, Pa, K.
const DENSITY: f64 = 1.204;
const VISCOSITY: f64 = 1.82e-5;
const CONDUCTIVITY: f64 = 0.0257;
const CAPACITY: f64 = 1005.0;
const ROOM: f64 = 293.15;
const PRESSURE: f64 = 101_325.0;
const SUTHERLAND: f64 = 110.5;
const EDDIES: [f64; 2] = [0.17, 0.5];
/// Part de la chaleur d'une flamme qui est rayonnée (guide de FDS : 0,3 à 0,4).
const RADIATED: f64 = 0.35;
/// Fumée par kilogramme de combustible : ordre de grandeur.
const SMOKE: f64 = 0.05;
/// Masse volumique du pétrole brut, en kg/m³ (Babrauskas 1983 : 830 à 880).
pub const CRUDE_DENSITY: f64 = 855.0;
/// Température (K) et chaleur (J/kg) qui changent le bois en gaz, et chaleur que ce gaz
/// dégage en brûlant (J/kg) : ordres de grandeur.
const PYROLYSIS: f64 = 620.0;
const PYROLYSIS_HEAT: f64 = 1.8e6;
const WOOD_HEAT: f64 = 13e6;
/// Flux (W/m²) qu'une surface en feu reçoit de sa propre flamme, trop mince pour les
/// mailles : ordre de grandeur.
const OWN_FLAME: f64 = 25e3;
/// Les pièces chauffent et se consument tant de fois plus vite qu'en vrai : un cube de
/// 40 cm mettrait des heures à brûler. La flamme, elle, a sa vraie puissance.
pub const HASTE: f64 = 30.0;
/// Pas de la chaleur dans une pièce, par pas du feu.
const PARTS: u32 = 4;
/// Échange avec l'air et avec un liquide, en W/(m²·K).
const TO_AIR: f64 = 15.0;
const TO_LIQUID: f64 = 1000.0;
const EMISSIVITY: f64 = 0.9;
const STEFAN: f64 = 5.670_374e-8;
/// Température (K) des suies qui éclairent dans une flamme, et celle au-dessus de laquelle
/// une pièce éclaire assez pour compter.
const SOOT: f64 = 1400.0;
const GLOWING: f64 = 900.0;
/// Chaleur pour chauffer 1 kg d'eau de 20 à 100 °C et la faire bouillir, en J/kg.
const STEAMING: f64 = 2.59e6;
/// Chalumeau : durée d'un coup (s), et flux (W/m²).
const TORCH: f64 = 2.0;
const TORCHED: f64 = 100e3;
/// Au-delà de cette surface (m²), le chalumeau ne chauffe que l'endroit visé, sur ce rayon (m).
const LOCAL: f64 = 1.5;
const SPOT: f64 = 0.12;
/// Flux au bout de la flamme, en W/m² : ordre de grandeur.
const TIP: f64 = 250e3;
/// Vitesse où le feu s'étend sur le bois autour de l'endroit allumé, en m/s : ordre de grandeur.
const SPREAD: f64 = 1e-3;
/// Endroits chauffés gardés par pièce, au plus.
const SPOTS: usize = 12;
/// Durée où la flamme du chalumeau reste à l'écran après un coup, en s.
const BURNER: f64 = 0.4;
/// Une boîte d'air sans flamme est retirée après cette durée, en s.
const PATIENCE: f64 = 6.0;
/// Grains de flamme et de fumée au plus, et leur vie (s).
const GRAINS: usize = 600;
const LIFE: f64 = 3.0;

/// Nappe de combustible liquide.
#[derive(Debug, Clone, Copy)]
pub struct Pool {
    name: &'static str,
    /// Centre de la surface, et demi-côtés, en m.
    center: DVec3,
    half: [f64; 2],
    /// Masse qui s'évapore en brûlant, en kg/s, et sa chaleur (J/kg).
    rate: f64,
    heat: f64,
    /// Combustible restant et brûlé, en kg.
    left: f64,
    burned: f64,
    lit: bool,
    /// S'allume seule après ce temps, en s.
    fuse: Option<f64>,
}

/// Bac d'essence de la scène `feu` : demi-côté et hauteur, en m.
pub const TRAY: DVec3 = DVec3::new(0.4, 0.4, 0.04);

impl Pool {
    /// `burning` : débit d'une nappe très large (kg/(m²·s)), `kβ` (1/m) et chaleur (J/kg) de
    /// Babrauskas (1983).
    fn new(
        name: &'static str,
        center: DVec3,
        half: [f64; 2],
        burning: [f64; 3],
        left: f64,
    ) -> Self {
        let area = 4.0 * half[0] * half[1];
        let diameter = (4.0 * area / std::f64::consts::PI).sqrt();
        let [most, thickness, heat] = burning;
        Self {
            name,
            center,
            half,
            rate: area * most * -(-thickness * diameter).exp_m1(),
            heat,
            left,
            burned: 0.0,
            lit: false,
            fuse: None,
        }
    }

    /// Bac d'essence de 1 cm de fond, allumé tout de suite.
    pub fn gasoline() -> Self {
        let left = 4.0 * TRAY.x * TRAY.y * 0.01 * 740.0;
        let center = DVec3::Z * 2.0 * TRAY.z;
        let burning = [0.055, 2.1, 43.7e6];
        let mut pool = Self::new("ESSENCE", center, [TRAY.x, TRAY.y], burning, left);
        pool.fuse = Some(0.0);
        pool
    }

    /// `volume` (m³) de pétrole brut, de surface `level` : voir [`super::water::Tank::level`].
    pub fn crude(level: DVec3, volume: f64) -> Self {
        let left = volume * CRUDE_DENSITY;
        let burning = [0.0335, 2.8, 42.6e6];
        let center = DVec3::Z * level.z;
        let mut pool = Self::new("PETROLE", center, [level.x, level.y], burning, left);
        pool.fuse = Some(3.0);
        pool
    }

    fn near(&self, x: DVec3, margin: f64) -> bool {
        (x.x - self.center.x).abs() < self.half[0] + margin
            && (x.y - self.center.y).abs() < self.half[1] + margin
            && (x.z - self.center.z).abs() < margin
    }
}

/// Ce que le feu doit savoir d'une pièce.
pub struct Near {
    pub id: PartId,
    pub low: DVec3,
    pub high: DVec3,
    pub position: DVec3,
    pub orientation: DQuat,
    pub shape: Arc<dyn Shape>,
    pub hitbox: Arc<Hitbox>,
    pub material: &'static Material,
    /// En kg.
    pub mass: f64,
    /// Température du liquide où elle trempe (K), et part de sa surface mouillée.
    pub wet: Option<(f64, f64)>,
}

/// Endroit chauffé d'une grande pièce, dans son repère.
#[derive(Clone)]
struct Spot {
    at: DVec3,
    normal: DVec3,
    radius: f64,
    skin: Skin,
    /// Coup de chalumeau en cours, en s.
    torch: f64,
    lit: bool,
    burnt: bool,
}

struct Piece {
    skin: Skin,
    /// État de départ de la matière, pour un endroit chauffé.
    cold: Skin,
    spots: Vec<Spot>,
    pose: (DVec3, DQuat),
    name: &'static str,
    wood: bool,
    /// Matière qui brûle : température où elle se décompose (K), chaleur que cela coûte
    /// et chaleur que ses gaz rendent en brûlant (J/kg). Bois, ou matière créée.
    burns: Option<[f64; 3]>,
    /// La matière fond au lieu de brûler : `burns` donne alors sa fusion et sa chaleur
    /// latente, sans gaz combustible.
    melts: bool,
    /// Explosif créé : température où il détone (K) et énergie libérée (J/kg).
    blast: Option<[f64; 2]>,
    metal: bool,
    /// Le métal, s'il peut brûler en bloc.
    fuel: Option<MetalFire>,
    /// Centre et demi-taille, pour dessiner la flamme.
    place: (DVec3, DVec3),
    /// Aire et masse au départ (m², kg), et masse brûlée (kg).
    area: f64,
    mass: f64,
    burned: f64,
    lit: bool,
    /// Dihydrogène que l'eau tire du métal en feu, en mol/(m²·s).
    flare: f64,
    /// Coup de chalumeau en cours, en s.
    torch: f64,
    /// Eau qu'elle a fait bouillir depuis la dernière fois, en kg.
    boiled: f64,
    /// Chaleur que l'air enfermé lui a prise depuis la dernière fois, en J.
    drawn: f64,
    /// Échange avec un liquide au plus, en W/(m²·K).
    grip: f64,
    /// `π k ρ c` de sa matière.
    ready: f64,
}

/// Échange avec un liquide : la surface d'un isolant prend vite sa température, et la
/// dépasserait pendant un pas au-delà.
fn grip(ready: f64, haste: f64) -> f64 {
    let step = haste * STRIDE as f64 * TIME_STEP;
    TO_LIQUID.min(0.25 * (ready / step).sqrt())
}

impl Piece {
    /// Conductivité (W/(m·K)) et chaleur massique (J/(kg·K)) : ordres de grandeur.
    fn new(near: &Near, area: f64, haste: f64) -> Option<Self> {
        let [conductivity, capacity] = match (near.material.family, near.material.name) {
            (Family::Wood, _) => [0.15, 1500.0],
            (_, "ALUMINIUM" | "ALU 6061" | "ALU 2014") => [200.0, 900.0],
            (_, "CUIVRE") => [390.0, 390.0],
            (_, "MAGNESIUM") => [156.0, 1020.0],
            (_, "LITHIUM") => [85.0, 3580.0],
            (_, "SODIUM") => [142.0, 1230.0],
            // Les cristaux des semi-conducteurs conduisent bien la chaleur.
            (_, name) if name.starts_with("SILICIUM") => [148.0, 700.0],
            (_, name) if name.starts_with("INGAN") => [130.0, 490.0],
            (_, name) if name.starts_with("ALINGAP") => [10.0, 400.0],
            (Family::Alloy | Family::Metal, _) => [45.0, 500.0],
            (Family::Plastic, _) => [0.25, 1000.0],
            _ => [1.5, 850.0],
        };
        // La masse compte, pas le volume : une boule peut être creuse.
        let depth = near.mass / (near.material.density * area);
        let skin = Skin::new(conductivity, near.material.density, capacity, depth, ROOM).ok()?;
        let ready = std::f64::consts::PI * conductivity * near.material.density * capacity;
        let wood = near.material.family == Family::Wood;
        let fate = creations::fate(near.material.name);
        // Un combustible qui fond avant de s'allumer prend feu dès sa fusion, comme une
        // bougie ; ce qui ne brûle pas fond seulement.
        let melting = fate.melts.filter(|_| fate.burns.is_none());
        let flaming = fate.burns.map(|[start, cost, heat]| {
            let soonest = fate.melts.map_or(start, |[t, _]| t.min(start));
            [soonest, cost, heat]
        });
        let burns = if wood {
            Some([PYROLYSIS, PYROLYSIS_HEAT, WOOD_HEAT])
        } else {
            flaming.or(melting.map(|[t, latent]| [t, latent, 0.0]))
        };
        let skin = match burns {
            Some([start, cost, _]) => skin.with_pyrolysis(start, cost).ok()?,
            None => skin,
        };
        Some(Self {
            cold: skin.clone(),
            skin,
            spots: Vec::new(),
            pose: (near.position, near.orientation),
            name: near.material.name,
            wood,
            burns,
            melts: melting.is_some(),
            blast: fate.blast,
            metal: matches!(near.material.family, Family::Alloy | Family::Metal),
            fuel: match near.material.name {
                "LITHIUM" => Some(MetalFire::Lithium),
                "SODIUM" => Some(MetalFire::Sodium),
                "MAGNESIUM" => Some(MetalFire::Magnesium),
                _ => None,
            },
            place: (near.low, near.high),
            area,
            mass: near.mass,
            burned: 0.0,
            lit: false,
            flare: 0.0,
            torch: 0.0,
            boiled: 0.0,
            drawn: 0.0,
            ready,
            grip: grip(ready, haste),
        })
    }

    fn left(&self) -> f64 {
        (1.0 - self.burned / self.mass).max(0.0)
    }

    /// Chauffe la pièce au point `at` du monde, de normale `normal`.
    fn aim(&mut self, near: &Near, (at, normal): (DVec3, DVec3)) {
        let back = near.orientation.inverse();
        let (at, normal) = (back * (at - near.position), back * normal);
        let close = (self.spots.iter_mut()).find(|s| s.at.distance(at) < 0.5 * s.radius);
        if let Some(spot) = close {
            spot.torch = TORCH;
            return;
        }
        if self.spots.len() >= SPOTS {
            // Le plus ancien qui ne brûle pas laisse sa place.
            let old = self.spots.iter().position(|s| !s.lit).unwrap_or(0);
            self.spots.remove(old);
        }
        self.spots.push(Spot {
            at,
            normal,
            radius: SPOT,
            skin: self.cold.clone(),
            torch: TORCH,
            lit: false,
            burnt: false,
        });
    }

    /// Température la plus haute de la surface, en K.
    fn hottest(&self) -> f64 {
        (self.spots.iter().map(|s| s.skin.surface())).fold(self.skin.surface(), f64::max)
    }
}

/// Air de la boîte.
struct Gas {
    flow: Flow,
    origin: DVec3,
    side: f64,
    /// Temps passé sans flamme, en s.
    quiet: f64,
    /// Pièces que l'air contourne, dans l'ordre des corps de `flow`, et leur masse (kg).
    solids: Vec<(PartId, f64)>,
}

struct Grain {
    x: DVec3,
    age: f64,
    /// Un grain sur trois devient de la fumée ; les autres s'effacent avec la flamme.
    smokes: bool,
}

pub struct Fires {
    law: Combustion,
    /// Chaleur du combustible gazeux de l'écoulement, en J/kg.
    heat: f64,
    gas: Option<Gas>,
    pool: Option<Pool>,
    pieces: BTreeMap<PartId, Piece>,
    grains: VecDeque<Grain>,
    /// Dernière pièce chauffée au chalumeau.
    aimed: Option<PartId>,
    /// Flamme du chalumeau : bout, direction d'où elle vient, et temps où elle se voit (s).
    burner: Option<(DVec3, DVec3, f64)>,
    steps: u64,
    born: u32,
    /// Les pièces chauffent tant de fois plus vite qu'en vrai.
    haste: f64,
}

impl Fires {
    pub fn new(pool: Option<Pool>) -> Self {
        // Tout combustible brûle comme de l'essence, à masse corrigée de sa chaleur.
        let reaction = Reaction::combustion(Species::isooctane()).expect("combustion de l'essence");
        let heat = reaction.heating_value();
        let law = Combustion::new(heat, reaction.needs(Species::oxygen()))
            .and_then(|law| law.with_radiation(RADIATED))
            .and_then(|law| law.with_smoke(SMOKE))
            .expect("loi du feu");
        Self {
            law,
            heat,
            gas: None,
            pool,
            pieces: BTreeMap::new(),
            grains: VecDeque::new(),
            aimed: None,
            burner: None,
            steps: 0,
            born: 0,
            haste: HASTE,
        }
    }

    pub fn with_haste(mut self, haste: f64) -> Self {
        self.set_haste(haste);
        self
    }

    /// Les pièces chauffent et se consument `haste` fois plus vite qu'en vrai.
    pub fn set_haste(&mut self, haste: f64) {
        self.haste = haste;
        for piece in self.pieces.values_mut() {
            piece.grip = grip(piece.ready, haste);
        }
    }

    fn air(&self, center: DVec3, side: f64) -> Result<Gas, FluidError> {
        let size = DVec3::from_array(CELLS.map(|n| n as f64 * side));
        let grid = Grid::new(CELLS, [side; 3], [Boundary::STILL; 3])?;
        let mut heat = Heat::new(CONDUCTIVITY, CAPACITY, 1.0 / ROOM, ROOM)?
            .as_gas(PRESSURE)?
            .with_sutherland(SUTHERLAND)?
            .bounded();
        for a in 0..3 {
            heat = heat.with_walls(a, ThermalWall::Insulated, ThermalWall::Insulated)?;
        }
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let few = engine_core::Compute::with_threads(threads.saturating_sub(2).clamp(1, 6))
            .unwrap_or_else(|_| engine_core::Compute::serial());
        let flow = Flow::new(grid, Fluid::new(DENSITY, VISCOSITY)?, GRAVITY, |_| {
            DVec3::ZERO
        })?
        .with_heat(heat, |_| ROOM)?
        .with_subgrid(EDDIES[0], EDDIES[1])?
        .with_combustion(self.law)?
        .with_fresh_air(|x| {
            let edge = (x.x.min(size.x - x.x)).min(x.y.min(size.y - x.y));
            f64::from(u8::from(edge < side || size.z - x.z < side)) * DRAFT
        })?
        .with_volume_error(1e-4)?
        .with_compute(few);
        Ok(Gas {
            flow,
            origin: DVec3::new(center.x - 0.5 * size.x, center.y - 0.5 * size.y, 0.0),
            side,
            quiet: 0.0,
            solids: Vec::new(),
        })
    }

    /// Place la boîte d'air autour de `center`, si aucun feu n'en occupe déjà une. Faux si
    /// `center` reste hors de la boîte.
    fn surround(&mut self, center: DVec3, side: f64) -> bool {
        if self.gas.is_none() {
            self.gas = self.air(center, side).ok();
        }
        self.gas.as_ref().is_some_and(|gas| {
            let local = (center - gas.origin) / gas.side;
            (0..3).all(|a| local[a] >= 0.0 && local[a] < CELLS[a] as f64)
        })
    }

    /// Montre la flamme du chalumeau, de bout `x`, venue de la direction `from`.
    pub fn burner(&mut self, x: DVec3, from: DVec3) {
        self.burner = Some((x, from, BURNER));
    }

    /// Un coup de chalumeau sur une pièce, à l'endroit `spot` (point et normale) si elle est
    /// grande. Faux si elle est trop loin du feu en cours.
    pub fn torch(
        &mut self,
        near: &Near,
        spot: Option<(DVec3, DVec3)>,
        area: impl Fn() -> f64,
    ) -> bool {
        if let Entry::Vacant(place) = self.pieces.entry(near.id) {
            let Some(piece) = Piece::new(near, area(), self.haste) else {
                return false;
            };
            place.insert(piece);
        }
        // Une pièce déjà en feu, ou en métal qui brûle, chauffe d'un bloc.
        let whole = |p: &Piece| p.area < LOCAL || p.lit || p.fuel.is_some();
        let spot = spot.filter(|_| !self.pieces.get(&near.id).is_none_or(whole));
        // Ce qui flambe a besoin d'air ; ce qui fond ou chauffe seulement, non.
        let flames = (self.pieces.get(&near.id)).is_some_and(|p| p.burns.is_some() && !p.melts);
        let center = spot.map_or(0.5 * (near.low + near.high), |(x, _)| x);
        if flames && !self.surround(center, SMALL) {
            return false;
        }
        self.aimed = Some(near.id);
        if let Some(piece) = self.pieces.get_mut(&near.id) {
            match spot {
                Some(spot) => piece.aim(near, spot),
                None => piece.torch = TORCH,
            }
        }
        true
    }

    /// Allume la nappe si elle passe à moins de `reach` (m) du point `x`.
    pub fn spark(&mut self, x: DVec3, reach: f64) -> bool {
        match &mut self.pool {
            Some(pool) if pool.left > 0.0 && pool.near(x, reach) => {
                pool.lit = true;
                pool.fuse = None;
                true
            }
            _ => false,
        }
    }

    /// Hauteur de la surface de la nappe.
    pub fn pool_height(&self) -> Option<f64> {
        self.pool.map(|pool| pool.center.z)
    }

    /// La surface de la nappe est maintenant à la hauteur `z` (m).
    pub fn raise_pool(&mut self, z: f64) {
        if let Some(pool) = &mut self.pool {
            pool.center.z = z;
        }
    }

    /// Avance d'un pas de la scène. `nearby` donne les pièces, `area` l'aire de l'une
    /// d'elles. Rend les pièces qui ont brûlé, et la part de masse qui leur reste.
    pub fn step(
        &mut self,
        nearby: impl FnOnce() -> Vec<Near>,
        area: impl Fn(PartId) -> f64,
    ) -> Result<Vec<(PartId, f64)>, FluidError> {
        self.steps += 1;
        if !self.steps.is_multiple_of(STRIDE) {
            return Ok(Vec::new());
        }
        let dt = STRIDE as f64 * TIME_STEP;

        self.burner = (self.burner)
            .map(|(x, from, left)| (x, from, left - dt))
            .filter(|(.., left)| *left > 0.0);
        if let Some(pool) = &mut self.pool {
            if let Some(fuse) = &mut pool.fuse {
                *fuse -= dt;
                if *fuse <= 0.0 {
                    (pool.fuse, pool.lit) = (None, true);
                }
            }
            if pool.lit && self.gas.is_none() {
                let (center, wide) = (pool.center, pool.half[0].max(pool.half[1]));
                let side = if wide > 0.6 { LARGE } else { SMALL };
                self.surround(center, side);
            }
        }
        if self.gas.is_none() && self.pieces.is_empty() {
            return Ok(Vec::new());
        }
        let near = nearby();
        self.pieces.retain(|id, _| near.iter().any(|n| n.id == *id));
        let burned = self.heat_pieces(&near, area, dt)?;
        self.carry_grains(dt);
        Ok(burned)
    }

    fn heat_pieces(
        &mut self,
        near: &[Near],
        area: impl Fn(PartId) -> f64,
        dt: f64,
    ) -> Result<Vec<(PartId, f64)>, FluidError> {
        let haste = self.haste;
        if let Some(gas) = &mut self.gas {
            gas.surround(near)?;
        }
        let mut supply = vec![0.0; CELLS.iter().product()];
        let mut sparks = vec![false; supply.len()];
        let mut burned = Vec::new();
        // Mailles en feu : place, et puissance rayonnée (W).
        let flames: Vec<(usize, DVec3, f64)> = self
            .gas
            .iter()
            .flat_map(|gas| {
                let share = RADIATED / (1.0 - RADIATED) * gas.side.powi(3);
                let powers = gas.flow.flames().unwrap_or_default();
                (powers.iter().enumerate().filter(|(_, p)| **p > 0.0))
                    .map(move |(i, p)| (i, gas.origin + gas.flow.grid().cell_center(i), p * share))
            })
            .collect();
        let groups = grouped(&flames);
        for piece in near {
            let shown: Vec<bool> = groups
                .iter()
                .map(|(x, _)| !is_shaded(*x, piece, near))
                .collect();
            let near = piece;
            let cells = self
                .gas
                .as_ref()
                .map_or_else(Vec::new, |gas| gas.touching(near));
            if !self.pieces.contains_key(&near.id) {
                // Une pièce loin de tout feu n'a pas besoin d'être suivie.
                let Some(piece) =
                    (!cells.is_empty()).then(|| Piece::new(near, area(near.id), self.haste))
                else {
                    continue;
                };
                self.pieces.extend(piece.map(|piece| (near.id, piece)));
            }
            let Some(piece) = self.pieces.get_mut(&near.id) else {
                continue;
            };
            piece.place = (0.5 * (near.low + near.high), 0.5 * (near.high - near.low));
            if piece.fuel.is_some() {
                // L'eau ou l'air humide a pu en ronger aussi.
                piece.burned = piece.burned.max(piece.mass - near.mass);
            }
            let center = 0.5 * (near.low + near.high);
            let size = 0.5 * (near.high - near.low).max_element();
            piece.pose = (near.position, near.orientation);
            // Le feu d'un endroit allumé reste à cet endroit, jusqu'à prendre partout.
            let local = piece.spots.iter().any(|spot| spot.lit);
            let own = !local && flames.iter().any(|(i, ..)| cells.contains(i));
            let before = piece.burned;
            let left = piece.left();
            for spot in &mut piece.spots {
                let (liquid, share) = near.wet.unwrap_or((ROOM, 0.0));
                let mut absorbed = 0.0;
                if spot.torch > 0.0 {
                    spot.torch -= dt;
                    absorbed += TIP;
                    spot.lit |= piece.burns.is_some() && !piece.melts;
                }
                if spot.lit {
                    absorbed += OWN_FLAME;
                }
                let (to_liquid, to_air) = (share * piece.grip, (1.0 - share) * TO_AIR);
                let exchange = to_liquid + to_air;
                let around = Surroundings {
                    gas: (to_liquid * liquid + to_air * ROOM) / exchange,
                    exchange,
                    absorbed: (1.0 - share) * absorbed,
                    room: ROOM,
                    emissivity: EMISSIVITY,
                };
                let mut lost = 0.0;
                for _ in 0..PARTS {
                    lost += (spot.skin.advance(&around, haste * dt / f64::from(PARTS)))
                        .map_err(|_| FluidError::InvalidInput("température d'une pièce"))?;
                }
                spot.burnt |= lost > 0.0;
                // Le temps que la surface donne son gaz, le chalumeau l'entretient.
                spot.lit &= lost > 0.0 || spot.torch > 0.0;
                if lost == 0.0 {
                    continue;
                }
                spot.radius += SPREAD * haste * dt;
                let lost = lost * std::f64::consts::PI * spot.radius * spot.radius * left;
                piece.burned += lost;
                if let Some(air) = &self.gas {
                    let x = near.position + near.orientation * spot.at;
                    let reach = spot.radius.max(0.9 * air.side);
                    let close = |i: &usize| {
                        let cell = air.origin + air.flow.grid().cell_center(*i);
                        cell.distance(x) < reach
                    };
                    let cells = air.free(cells.iter().copied().filter(close).collect());
                    let volume = cells.len() as f64 * air.side.powi(3);
                    for &i in &cells {
                        supply[i] += lost / (haste * dt) * piece.burns.map_or(WOOD_HEAT, |b| b[2])
                            / self.heat
                            / volume;
                        sparks[i] |= spot.lit;
                    }
                }
            }
            if piece.burned > before {
                burned.push((near.id, piece.left()));
            }
            // Le feu a pris sur la moitié de la pièce : elle brûle entière.
            let wide = |s: &Spot| 2.0 * std::f64::consts::PI * s.radius * s.radius > piece.area;
            if let Some(rank) = piece.spots.iter().position(|s| s.lit && wide(s)) {
                piece.skin = piece.spots[rank].skin.clone();
                piece.lit = true;
                piece.spots.clear();
            }
            let mut absorbed = 0.0;
            let seen = (groups.iter().zip(&shown)).filter(|(_, shown)| **shown);
            for (i, x, power) in seen.flat_map(|((_, flames), _)| flames) {
                if cells.contains(i) {
                    continue;
                }
                // La moitié de la surface est tournée vers la flamme.
                let far = (*x - center).length().max(size + 0.1);
                absorbed += 0.5 * EMISSIVITY * power / (4.0 * std::f64::consts::PI * far * far);
            }
            if own {
                absorbed += OWN_FLAME;
            }
            if piece.torch > 0.0 {
                piece.torch -= dt;
                absorbed += TORCHED;
                // Sur la part mouillée, le chalumeau sèche d'abord l'eau.
                let share = near.wet.map_or(0.0, |(_, share)| share);
                piece.boiled += share * TORCHED * piece.area * haste * dt / STEAMING;
                piece.lit |= piece.burns.is_some() && !piece.melts;
            }
            let mut gas = ROOM;
            if let (Some(air), false) = (&self.gas, cells.is_empty()) {
                let t = air.flow.temperature().unwrap_or_default();
                gas = cells.iter().map(|i| t[*i]).sum::<f64>() / cells.len() as f64;
            }
            // La part mouillée donne sa chaleur au liquide, l'autre à l'air.
            let (liquid, share) = near.wet.unwrap_or((ROOM, 0.0));
            let fuel = (piece.fuel)
                .filter(|metal| share < 1.0 && piece.skin.surface() >= metal.ignition());
            // L'eau qui bout sur le métal en feu l'oxyde aussi ; son froid est compté plus bas.
            let sprayed = fuel.map(|metal| {
                let hotter = (piece.skin.surface() - liquid).max(0.0);
                metal.sprayed(TO_LIQUID * hotter / STEAMING)
            });
            if let (Some(metal), Some(sprayed)) = (fuel, sprayed) {
                absorbed += metal.kept() + share / (1.0 - share) * sprayed.kept;
            }
            piece.flare = sprayed.map_or(0.0, |s| (share * s.hydrogen).min(1.0));
            let (to_liquid, to_air) = (share * TO_LIQUID, (1.0 - share) * TO_AIR);
            let exchange = to_liquid + to_air;
            let gas = (to_liquid * liquid + to_air * gas) / exchange;
            // La chaleur d'une pièce est accélérée, pas celle de l'air enfermé.
            let drawn = std::mem::take(&mut piece.drawn) / (piece.area * haste * dt);
            let absorbed = (1.0 - share) * absorbed - drawn;
            let around = Surroundings {
                gas,
                exchange,
                absorbed,
                room: ROOM,
                emissivity: EMISSIVITY,
            };
            let mut lost = 0.0;
            for _ in 0..PARTS {
                lost += (piece.skin.advance(&around, haste * dt / f64::from(PARTS)))
                    .map_err(|_| FluidError::InvalidInput("température d'une pièce"))?;
                let hotter = (piece.skin.surface() - liquid).max(0.0);
                piece.boiled +=
                    to_liquid * hotter * piece.area * haste * dt / f64::from(PARTS) / STEAMING;
            }
            if piece.fuel.is_some() {
                piece.lit = fuel.is_some();
                if let Some(metal) = fuel {
                    let area = piece.area * piece.left().powf(2.0 / 3.0);
                    let more = sprayed.map_or(0.0, |s| share * s.burned);
                    piece.burned += (metal.rate() + more) * area * haste * dt;
                    burned.push((near.id, piece.left()));
                }
                continue;
            }
            // Le gaz du bois prend feu au contact d'une flamme.
            piece.lit = !piece.melts && lost > 0.0 && (piece.lit || own);
            if lost == 0.0 {
                continue;
            }
            let lost = lost * piece.area * piece.left().powf(2.0 / 3.0);
            if let (Some(air), false) = (&self.gas, cells.is_empty()) {
                // Le gaz du bois sort dans l'air, pas dans une pièce.
                let cells = air.free(cells);
                let volume = cells.len() as f64 * air.side.powi(3);
                for &i in &cells {
                    supply[i] += lost / (haste * dt) * piece.burns.map_or(WOOD_HEAT, |b| b[2])
                        / self.heat
                        / volume;
                    sparks[i] |= piece.lit;
                }
            }
            piece.burned += lost;
            burned.push((near.id, piece.left()));
        }
        if let (Some(pool), Some(gas)) = (&mut self.pool, &self.gas)
            && pool.lit
        {
            let level = ((pool.center.z - gas.origin.z) / gas.side) as usize;
            let grid = gas.flow.grid();
            let cells: Vec<usize> = (0..CELLS[0] * CELLS[1])
                .filter_map(|k| grid.index([k % CELLS[0], k / CELLS[0], level]))
                .filter(|&i| {
                    let x = (gas.origin + grid.cell_center(i) - pool.center).abs();
                    x.x < pool.half[0] && x.y < pool.half[1]
                })
                .collect();
            let cells = gas.free(cells);
            let lost = (pool.rate * dt).min(pool.left);
            for &i in &cells {
                let volume = cells.len() as f64 * gas.side.powi(3);
                supply[i] += lost / dt * pool.heat / self.heat / volume;
                sparks[i] = true;
            }
            pool.left -= lost;
            pool.burned += lost;
            pool.lit = pool.left > 0.0;
        }
        if let Some(gas) = &mut self.gas {
            gas.flow.set_fuel_supply(&supply)?;
            let side = gas.side;
            let grid = *gas.flow.grid();
            gas.flow.ignite(|x| {
                let cell = std::array::from_fn(|a| (x[a] / side) as usize);
                grid.index(cell).is_some_and(|i| sparks[i])
            })?;
            let result = gas.flow.advance(dt);
            let active = sparks.contains(&true) || gas.flow.heat_release() > 0.0;
            gas.quiet = if active { 0.0 } else { gas.quiet + dt };
            if gas.quiet > PATIENCE || result.is_err() {
                self.gas = None;
            }
            result?;
        }
        Ok(burned)
    }

    fn carry_grains(&mut self, dt: f64) {
        let Some(gas) = &self.gas else {
            self.grains.clear();
            return;
        };
        for grain in &mut self.grains {
            grain.age += dt;
            let local = grain.x - gas.origin;
            let middle = local + 0.5 * dt * gas.flow.velocity_at(local);
            grain.x += dt * gas.flow.velocity_at(middle);
        }
        let top = gas.origin.z + (CELLS[2] as f64 - 0.5) * gas.side;
        let powers = gas.flow.flames().unwrap_or_default();
        self.grains.retain(|g| {
            let alight = || gas.cell(g.x).is_some_and(|i| powers[i] > 0.0);
            g.age < LIFE && g.x.z < top && (g.smokes || alight())
        });
        let total: f64 = powers.iter().sum();
        if total <= 0.0 {
            return;
        }
        // Naissent dans les flammes, d'autant plus qu'elles sont fortes. Suite de Weyl.
        let births = 3 + (gas.flow.heat_release() / 1e5).min(13.0) as usize;
        for _ in 0..births {
            self.born += 1;
            let part = |ratio: f64| (f64::from(self.born) * ratio).fract();
            let mut left = part(5f64.sqrt()) * total;
            let cell = powers.iter().position(|p| {
                left -= p;
                left <= 0.0
            });
            let Some(cell) = cell else { continue };
            let shift = DVec3::new(part(2f64.sqrt()), part(3f64.sqrt()), part(7f64.sqrt())) - 0.5;
            let x = gas.origin + gas.flow.grid().cell_center(cell) + gas.side * shift;
            self.grains.push_back(Grain {
                x,
                age: 0.0,
                smokes: self.born.is_multiple_of(3),
            });
        }
        while self.grains.len() > GRAINS {
            self.grains.pop_front();
        }
    }

    /// Ce qui rayonne assez pour compter : les flammes, et les pièces au rouge.
    pub fn glows(&self) -> impl Iterator<Item = Glow> + '_ {
        let flames: Vec<(usize, DVec3, f64)> = (self.gas.iter())
            .flat_map(|gas| {
                let share = RADIATED / (1.0 - RADIATED) * gas.side.powi(3);
                let powers = gas.flow.flames().unwrap_or_default();
                (powers.iter().enumerate().filter(|(_, p)| **p > 0.0))
                    .map(move |(i, p)| (i, gas.origin + gas.flow.grid().cell_center(i), p * share))
            })
            .collect();
        let side = self.gas.as_ref().map_or(0.0, |gas| gas.side);
        let flames = grouped(&flames)
            .into_iter()
            .map(move |(place, cells)| Glow {
                part: None,
                place,
                power: cells.iter().map(|(.., power)| power).sum(),
                area: 6.0 * side * side,
                temperature: SOOT,
            });
        let red = (self.pieces.iter()).filter_map(|(id, piece)| {
            let t = piece.skin.surface();
            (t > GLOWING).then(|| Glow {
                part: Some(*id),
                place: piece.place.0,
                power: EMISSIVITY * STEFAN * t.powi(4) * piece.area,
                area: piece.area,
                temperature: t,
            })
        });
        flames.chain(red)
    }

    /// Couleur d'une pièce que le feu a changée : noircie, ou rougeoyante.
    pub fn color(&self, id: PartId, plain: [f32; 3]) -> Option<[f32; 3]> {
        let piece = self.pieces.get(&id)?;
        if let Some(metal) = piece.fuel {
            return if piece.lit {
                Some(flame(metal))
            } else if piece.burned > 0.02 * piece.mass {
                // Une croûte d'oxyde.
                Some([0.90, 0.90, 0.88])
            } else {
                glow(piece.skin.surface())
            };
        }
        if piece.burned > 0.0 && piece.spots.is_empty() {
            // Tout à fait noir quand 2 % de la masse a brûlé.
            let char = (50.0 * piece.burned / piece.mass).min(1.0) as f32;
            return Some(std::array::from_fn(|k| {
                plain[k] + char * ([0.05, 0.045, 0.04][k] - plain[k])
            }));
        }
        glow(piece.skin.surface())
    }

    /// Température de l'air du feu au point `x`, en K.
    #[cfg(test)]
    pub fn air_at(&self, x: DVec3) -> Option<f64> {
        let gas = self.gas.as_ref()?;
        Some(gas.flow.temperature()?[gas.cell(x)?])
    }

    /// Suit une pièce, qu'un liquide enfermé touche.
    pub fn follow(&mut self, near: &Near, area: impl Fn() -> f64) {
        if let Entry::Vacant(place) = self.pieces.entry(near.id)
            && let Some(piece) = Piece::new(near, area(), self.haste)
        {
            place.insert(piece);
        }
    }

    /// Échange d'une pièce suivie avec un liquide, en W/(m²·K).
    pub fn grip(&self, id: PartId) -> Option<f64> {
        self.pieces.get(&id).map(|piece| piece.grip)
    }

    /// Température de la surface d'une pièce suivie, en K.
    pub fn surface(&self, id: PartId) -> Option<f64> {
        self.pieces.get(&id).map(|piece| piece.skin.surface())
    }

    /// Dernier endroit chauffé d'une pièce : sa place, et sa température en K.
    #[cfg(test)]
    pub fn spot(&self, id: PartId) -> Option<(DVec3, f64)> {
        let piece = self.pieces.get(&id)?;
        let spot = piece.spots.last()?;
        let (position, turn) = piece.pose;
        Some((position + turn * spot.at, spot.skin.surface()))
    }

    /// Prend de la chaleur (J) à une pièce suivie, ou lui en donne : l'air qu'elle enferme.
    pub fn draw(&mut self, id: PartId, heat: f64) {
        if let Some(piece) = self.pieces.get_mut(&id) {
            piece.drawn += heat;
        }
    }

    /// Masse qui reste d'une pièce suivie, en kg.
    pub fn mass(&self, id: PartId) -> Option<f64> {
        self.pieces.get(&id).map(|piece| piece.mass * piece.left())
    }

    /// Explosifs arrivés à leur température de détonation : la pièce et son énergie par
    /// kilogramme.
    pub fn take_detonated(&mut self) -> Vec<(PartId, f64)> {
        (self.pieces.iter_mut())
            .filter_map(|(id, piece)| {
                let [at, energy] = piece.blast?;
                (piece.hottest() >= at).then(|| {
                    piece.blast = None;
                    (*id, energy)
                })
            })
            .collect()
    }

    /// Eau que chaque pièce mouillée a fait bouillir depuis la dernière fois, en kg.
    pub fn take_boiled(&mut self) -> Vec<(PartId, f64)> {
        (self.pieces.iter_mut())
            .filter(|(_, piece)| piece.boiled > 0.0)
            .map(|(id, piece)| (*id, std::mem::take(&mut piece.boiled)))
            .collect()
    }

    /// Puissance du feu, en W.
    pub fn power(&self) -> f64 {
        (self.gas.as_ref()).map_or(0.0, |gas| gas.flow.heat_release())
    }

    /// Ce que l'écran dit du feu.
    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        if let Some(pool) = &self.pool {
            let state = match (pool.lit, pool.left > 0.0) {
                (true, _) => "EN FEU",
                (false, true) => "ETEINT   (K: ALLUMER)",
                (false, false) => "TOUT A BRULE",
            };
            lines.push(format!(
                "{}: {state}   BRULE: {:.2} KG   RESTE: {:.1} KG",
                pool.name, pool.burned, pool.left
            ));
        }
        if self.gas.is_some() {
            lines.push(format!("FEU: {:.0} KW", 1e-3 * self.power()));
        }
        let alight = |p: &&Piece| p.lit || p.spots.iter().any(|s| s.lit);
        let alight = self.pieces.values().filter(alight).count();
        if alight > 0 {
            lines.push(format!("PIECES EN FEU: {alight}"));
        }
        for piece in self.pieces.values().filter(|p| p.lit) {
            if let Some(metal) = piece.fuel {
                let area = piece.area * piece.left().powf(2.0 / 3.0);
                lines.push(format!(
                    "{} BRULE: {:.1} KW, SURFACE A {:.0} C, PEU D EAU L ATTISE, BEAUCOUP L ETEINT",
                    piece.name,
                    1e-3 * metal.power() * area,
                    piece.skin.surface() - 273.15
                ));
            }
        }
        if !self.pieces.is_empty() {
            lines.push(if self.haste > 1.0 {
                format!(
                    "CHALEUR DES PIECES ACCELEREE {:.0} FOIS (MENU O), FLAMMES EN TEMPS NORMAL",
                    self.haste
                )
            } else {
                "CHALEUR DES PIECES EN TEMPS REEL (MENU O): C EST LONG".into()
            });
        }
        if let Some(piece) = self.aimed.and_then(|id| self.pieces.get(&id)) {
            lines.push(format!(
                "CHALUMEAU: {}   SURFACE A {:.0} C",
                piece.name,
                piece.hottest() - 273.15
            ));
            if let Some(metal) = piece.fuel.filter(|_| !piece.lit) {
                lines.push(format!(
                    "IL PREND FEU VERS {:.0} C: CONTINUER A CHAUFFER",
                    metal.ignition() - 273.15
                ));
            } else if piece.metal && piece.fuel.is_none() {
                lines.push("EN BLOC, CE METAL NE PREND PAS FEU: IL PERD TROP DE CHALEUR".into());
            }
        }
        lines
    }

    /// Bac d'essence, flammes et fumée.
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
        let mut drawn = Vec::new();
        if self.pool.is_some_and(|pool| pool.name == "ESSENCE") {
            let at = DVec3::Z * TRAY.z;
            drawn.push(body(at, Mesh::Cube, TRAY, [0.20, 0.21, 0.23], 1.0));
        }
        for piece in self.pieces.values().filter(|p| p.lit) {
            if let Some(metal) = piece.fuel {
                let (center, half) = piece.place;
                // L'hydrogène qui brûle au-dessus grandit la flamme : dessin.
                let halo = (1.0 + piece.flare) * (1.3 * half + 0.05);
                drawn.push(body(center, Mesh::Puff, halo, flame(metal), 0.35));
                let smoke = DVec3::splat(half.max_element() + 0.05);
                let above = center + DVec3::Z * (half.z + 2.0 * smoke.x);
                drawn.push(body(above, Mesh::Puff, smoke, [0.92; 3], 0.25));
            }
        }
        for (piece, spot) in
            (self.pieces.values()).flat_map(|p| p.spots.iter().map(move |s| (p, s)))
        {
            let (position, turn) = piece.pose;
            let hot = glow(spot.skin.surface());
            let mark = if piece.wood {
                [0.05, 0.045, 0.04]
            } else {
                [0.16, 0.14, 0.13]
            };
            if !spot.burnt && hot.is_none() && spot.skin.surface() < 500.0 {
                continue;
            }
            // Un disque mince posé sur la surface, et le plus chaud au milieu.
            for (part, color) in [(1.0, Some(mark)), (0.75, hot)] {
                let Some(color) = color else { continue };
                let thick = if part < 1.0 { 3e-3 } else { 2e-3 };
                let scale = DVec3::new(part * spot.radius, part * spot.radius, thick);
                let mut disc = body(position + turn * spot.at, Mesh::Cylinder, scale, color, 1.0);
                disc.orientation = turn * DQuat::from_rotation_arc(DVec3::Z, spot.normal);
                drawn.push(disc);
            }
        }
        if let Some((x, from, _)) = self.burner {
            for k in 0..7 {
                let far = f64::from(k) / 6.0;
                let color = if k < 2 {
                    [1.0, 0.62, 0.18]
                } else {
                    [0.35, 0.62, 1.0]
                };
                let half = DVec3::splat(0.05 * (1.0 - 0.75 * far));
                drawn.push(body(x + 0.45 * far * from, Mesh::Puff, half, color, 0.85));
            }
        }
        let Some(gas) = &self.gas else {
            return drawn;
        };
        let t = gas.flow.temperature().unwrap_or_default();
        let powers = gas.flow.flames().unwrap_or_default();
        for grain in &self.grains {
            let Some(i) = gas.cell(grain.x) else {
                continue;
            };
            let young = (1.0 - grain.age / LIFE) as f32;
            let (color, opacity, size) = if powers[i] > 0.0 && t[i] > 750.0 {
                ([1.0, 0.80, 0.25], 0.60, 0.42)
            } else if powers[i] > 0.0 {
                ([1.0, 0.50, 0.08], 0.50, 0.40)
            } else if t[i] > 600.0 {
                ([0.85, 0.24, 0.04], 0.40, 0.36)
            } else {
                ([0.13, 0.12, 0.12], 0.35 * young, 0.55)
            };
            let half = DVec3::splat(size * gas.side * (1.0 + 0.3 * grain.age));
            drawn.push(body(grain.x, Mesh::Puff, half, color, opacity));
        }
        drawn
    }
}

/// Une source de rayonnement : flamme ou pièce au rouge.
pub struct Glow {
    pub part: Option<PartId>,
    pub place: DVec3,
    /// Puissance (W), surface (m²) et température (K).
    pub power: f64,
    pub area: f64,
    pub temperature: f64,
}

/// Couleur de la flamme d'un métal : rouge vif, jaune ou blanche.
fn flame(metal: MetalFire) -> [f32; 3] {
    match metal {
        MetalFire::Lithium => [1.0, 0.25, 0.30],
        MetalFire::Sodium => [1.0, 0.75, 0.15],
        _ => [1.0, 1.0, 0.97],
    }
}

/// Place moyenne d'un groupe de flammes, et ses mailles : place, centre et puissance.
type Group = (DVec3, Vec<(usize, DVec3, f64)>);

/// Flammes par groupes voisins : assez peu pour chercher ce qui les cache à chaque pièce.
fn grouped(flames: &[(usize, DVec3, f64)]) -> Vec<Group> {
    /// Côté d'un groupe, en m.
    const WIDE: f64 = 0.9;
    let mut groups: BTreeMap<[i64; 3], Vec<(usize, DVec3, f64)>> = BTreeMap::new();
    for flame in flames {
        let place = (flame.1 / WIDE).to_array().map(|x| x.floor() as i64);
        groups.entry(place).or_default().push(*flame);
    }
    (groups.into_values())
        .map(|flames| {
            let total: f64 = flames.iter().map(|(.., power)| power).sum();
            let middle: DVec3 = flames.iter().map(|(_, x, power)| *x * *power).sum();
            (middle / total, flames)
        })
        .collect()
}

/// Vrai si une autre pièce cache le centre de `piece` à une flamme placée en `x`.
fn is_shaded(x: DVec3, piece: &Near, all: &[Near]) -> bool {
    let path = piece.position - x;
    let (far, toward) = (path.length(), path.normalize_or_zero());
    all.iter()
        .filter(|other| other.id != piece.id)
        .any(|other| {
            let back = other.orientation.inverse();
            (other.hitbox)
                .hit(back * (x - other.position), back * toward)
                .is_some_and(|(distance, _)| distance < far)
        })
}

impl Gas {
    /// Place les pièces dans l'air, immobiles le temps d'un pas. Il ne contourne que les
    /// boules, capsules, cylindres, pavés et leurs assemblages.
    fn surround(&mut self, near: &[Near]) -> Result<(), FluidError> {
        /// Déplacement (m) sous lequel une pièce n'a pas bougé.
        const STILL: f64 = 1e-3;
        let size = DVec3::from_array(CELLS.map(|n| n as f64 * self.side));
        let inside: Vec<&Near> = (near.iter())
            .filter(|n| {
                let (low, high) = (n.low - self.origin, n.high - self.origin);
                high.cmpgt(DVec3::ZERO).all() && low.cmplt(size).all()
            })
            .filter(|n| n.shape.primitives().is_some())
            .collect();
        let same = self.solids.len() == inside.len()
            && (self.solids.iter().zip(&inside))
                .all(|((id, mass), n)| *id == n.id && (mass / n.mass - 1.0).abs() < 1e-9);
        if same {
            for (body, n) in self.flow.bodies_mut().iter_mut().zip(&inside) {
                let at = n.position - self.origin;
                if body.position.distance(at) > STILL
                    || body.orientation.dot(n.orientation).abs() < 1.0 - 1e-6
                {
                    (body.position, body.orientation) = (at, n.orientation);
                }
            }
            return Ok(());
        }
        while !self.flow.bodies().is_empty() {
            self.flow.remove_body(0);
        }
        self.solids.clear();
        for n in inside {
            let mut body = Body::new(&*n.shape, n.mass, n.position - self.origin)?
                .holding([true; 3])
                .without_spin();
            body.orientation = n.orientation;
            self.flow.add_body(body)?;
            self.solids.push((n.id, n.mass));
        }
        Ok(())
    }

    /// Celles de ces mailles dont le centre est dans l'air ; toutes s'il n'y en a aucune.
    fn free(&self, cells: Vec<usize>) -> Vec<usize> {
        let grid = self.flow.grid();
        let open: Vec<usize> = (cells.iter().copied())
            .filter(|&i| {
                let x = grid.cell_center(i);
                (self.flow.bodies().iter()).all(|body| !body.contains(x))
            })
            .collect();
        if open.is_empty() { cells } else { open }
    }

    /// Maille la plus proche d'un point du monde.
    fn cell(&self, x: DVec3) -> Option<usize> {
        let local = (x - self.origin) / self.side;
        (self.flow.grid()).index(std::array::from_fn(|a| {
            (local[a].max(0.0) as usize).min(CELLS[a] - 1)
        }))
    }

    /// Mailles qui touchent la pièce, ou en sont voisines ; aucune hors de la boîte.
    fn touching(&self, near: &Near) -> Vec<usize> {
        let edge = |x: DVec3, margin: f64| (x - self.origin) / self.side + margin;
        let (low, high) = (edge(near.low, -0.5), edge(near.high, 0.5));
        let size = DVec3::from_array(CELLS.map(|n| n as f64));
        if high.min_element() < 0.0 || low.cmpge(size).any() {
            return Vec::new();
        }
        let from = low.max(DVec3::ZERO);
        let to = high.min(size - 1e-9);
        let [x, y, z] = std::array::from_fn(|a| from[a] as usize..=to[a] as usize);
        let grid = self.flow.grid();
        z.flat_map(|k| y.clone().map(move |j| (j, k)))
            .flat_map(|(j, k)| x.clone().map(move |i| [i, j, k]))
            .filter_map(|cell| grid.index(cell))
            .collect()
    }
}
