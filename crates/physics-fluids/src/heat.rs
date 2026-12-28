//! Température transportée par l'écoulement, en Boussinesq ou en gaz dilatable.

use engine_core::Compute;

use crate::{FluidError, flow::Faces, grid::Links};

/// Une paroi vue par la chaleur.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ThermalWall {
    /// Rien ne passe.
    Insulated,
    /// Paroi tenue à cette température, en K.
    Temperature(f64),
    /// Chaleur donnée au fluide, en W/m² ; négative si la paroi refroidit.
    Flux(f64),
}

/// Propriétés thermiques du fluide et de ses parois.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heat {
    conductivity: f64,
    capacity: f64,
    expansion: f64,
    reference: f64,
    pub(crate) walls: [[ThermalWall; 2]; 3],
    bounded: bool,
    /// Pression de départ (Pa) d'un gaz parfait ; `None` : Boussinesq.
    gas: Option<f64>,
    /// Constante de Sutherland, en K.
    sutherland: Option<f64>,
}

impl Heat {
    /// Conductivité (W/(m·K)), chaleur massique à pression constante (J/(kg·K)),
    /// dilatation volumique (1/K ; `1/T` pour un gaz parfait) et température (K) où
    /// le fluide a sa masse volumique nominale. Parois isolantes.
    pub fn new(
        conductivity: f64,
        capacity: f64,
        expansion: f64,
        reference: f64,
    ) -> Result<Self, FluidError> {
        if !(conductivity.is_finite() && conductivity >= 0.0) {
            return Err(FluidError::InvalidInput("conductivité positive ou nulle"));
        }
        if !(capacity.is_finite() && capacity > 0.0) {
            return Err(FluidError::InvalidInput(
                "chaleur massique strictement positive",
            ));
        }
        if !(expansion.is_finite() && reference.is_finite()) {
            return Err(FluidError::InvalidInput("dilatation et température finies"));
        }
        Ok(Self {
            conductivity,
            capacity,
            expansion,
            reference,
            walls: [[ThermalWall::Insulated; 2]; 3],
            bounded: false,
            gas: None,
            sutherland: None,
        })
    }

    /// Traite le fluide comme un gaz parfait à la pression `pressure` (Pa) au départ : il
    /// se dilate en chauffant, `ρ = P / (r T)`, sans limite d'écart de température. La
    /// constante `r` est celle qui donne la masse volumique nominale à cette pression et
    /// à la température de référence. La boîte est fermée : la chauffer fait monter `P`.
    /// Les vitesses restent petites devant celle du son : ni son, ni choc. La dilatation
    /// donnée à [`Self::new`] ne sert plus.
    pub fn as_gas(mut self, pressure: f64) -> Result<Self, FluidError> {
        if !(pressure.is_finite() && pressure > 0.0 && self.reference > 0.0) {
            return Err(FluidError::InvalidInput(
                "gaz : pression et température de référence strictement positives",
            ));
        }
        self.gas = Some(pressure);
        Ok(self)
    }

    /// Fait varier la viscosité et la conductivité d'un gaz avec la température, à partir
    /// de leurs valeurs à la température de référence (loi de Sutherland ; `constant` vaut
    /// 110,5 K pour l'air). Sans effet sans [`Self::as_gas`].
    pub fn with_sutherland(mut self, constant: f64) -> Result<Self, FluidError> {
        if !(constant.is_finite() && constant >= 0.0) {
            return Err(FluidError::InvalidInput(
                "constante de Sutherland positive ou nulle",
            ));
        }
        self.sutherland = Some(constant);
        Ok(self)
    }

    /// Vrai pour un gaz dilatable.
    pub(crate) fn is_gas(&self) -> bool {
        self.gas.is_some()
    }

    /// Viscosité et conductivité à `t`, rapportées à celles de la référence.
    pub(crate) fn scale(&self, t: f64) -> f64 {
        match self.sutherland {
            Some(s) if self.is_gas() => {
                let ratio = t / self.reference;
                ratio * ratio.sqrt() * (self.reference + s) / (t + s)
            }
            _ => 1.0,
        }
    }

    /// Parois de l'axe, du côté des petites puis des grandes coordonnées. Sans effet
    /// sur un axe périodique.
    pub fn with_walls(
        mut self,
        axis: usize,
        low: ThermalWall,
        high: ThermalWall,
    ) -> Result<Self, FluidError> {
        for wall in [low, high] {
            if let ThermalWall::Temperature(value) | ThermalWall::Flux(value) = wall
                && !value.is_finite()
            {
                return Err(FluidError::InvalidInput("paroi thermique finie"));
            }
        }
        self.walls[axis] = [low, high];
        Ok(self)
    }

    /// Transport qui ne crée ni maximum ni minimum (limiteur de Koren), pour un
    /// maillage trop grossier. Un peu diffusif : sans lui, le transport est centré,
    /// d'ordre 2, sans diffusion ajoutée, mais il oscille près d'un front raide.
    pub fn bounded(mut self) -> Self {
        self.bounded = true;
        self
    }

    /// Dilatation volumique, en 1/K.
    pub fn expansion(&self) -> f64 {
        self.expansion
    }

    /// Température de référence, en K.
    pub fn reference(&self) -> f64 {
        self.reference
    }

    /// Chaleur massique, en J/(kg·K).
    pub fn capacity(&self) -> f64 {
        self.capacity
    }
}

/// Température en cours et tampons d'un pas.
#[derive(Debug, Clone)]
pub(crate) struct Warmth {
    pub(crate) heat: Heat,
    /// `ρ c`, en J/(m³·K).
    volumetric: f64,
    /// K, au centre des mailles.
    pub(crate) temperature: Vec<f64>,
    pub(crate) stage: Vec<f64>,
    pub(crate) rate: Vec<f64>,
    /// K/s, au centre des mailles ; vide sans source.
    source: Vec<f64>,
    /// Pression d'un gaz (Pa), uniforme à la vitesse du son près.
    pub(crate) pressure: f64,
    /// Constante du gaz parfait, en J/(kg·K).
    constant: f64,
}

impl Warmth {
    pub(crate) fn new(
        grid: &Links,
        heat: Heat,
        density: f64,
        temperature: Vec<f64>,
    ) -> Result<Self, FluidError> {
        if temperature.iter().any(|t| !t.is_finite()) {
            return Err(FluidError::InvalidInput("température initiale finie"));
        }
        let pressure = heat.gas.unwrap_or(0.0);
        let constant = pressure / (density * heat.reference);
        if heat.is_gas() {
            if temperature.iter().any(|t| *t <= 0.0) {
                return Err(FluidError::InvalidInput("gaz : températures en kelvins"));
            }
            if heat.capacity <= constant {
                return Err(FluidError::InvalidInput(
                    "gaz : chaleur massique plus grande que la constante du gaz",
                ));
            }
        }
        Ok(Self {
            pressure,
            constant,
            heat,
            volumetric: density * heat.capacity,
            stage: temperature.clone(),
            rate: vec![0.0; grid.len()],
            temperature,
            source: Vec::new(),
        })
    }

    pub(crate) fn set_source(&mut self, power: &[f64]) -> Result<(), FluidError> {
        if power.len() != self.temperature.len() || power.iter().any(|q| !q.is_finite()) {
            return Err(FluidError::InvalidInput(
                "une puissance finie par maille, en W/m³",
            ));
        }
        self.source.clear();
        self.source
            .extend(power.iter().map(|q| q / self.volumetric));
        Ok(())
    }

    /// Plus grand échauffement par la source, en K/s.
    pub(crate) fn hottest_source(&self) -> f64 {
        self.source.iter().fold(0.0, |m, q| m.max(q.abs()))
    }

    /// Diffusivité thermique, en m²/s.
    pub(crate) fn diffusivity(&self) -> f64 {
        self.heat.conductivity / self.volumetric
    }

    /// Écart de masse volumique relatif, changé de signe, à la face entre `i` et `j`.
    pub(crate) fn lift(&self, temperature: &[f64], i: usize, j: usize) -> f64 {
        let mean = 0.5 * (temperature[i] + temperature[j]);
        self.heat.expansion * (mean - self.heat.reference)
    }

    /// Plus grande pente de température entre mailles voisines, en K/m.
    pub(crate) fn steepest(&self, grid: &Links) -> f64 {
        let t = &self.temperature;
        (0..3)
            .map(|a| {
                (0..t.len())
                    .filter_map(|i| grid.neighbor(i, a, true).map(|j| (t[j] - t[i]).abs()))
                    .fold(0.0, f64::max)
                    / grid.spacing[a]
            })
            .fold(0.0, f64::hypot)
    }

    pub(crate) fn is_bounded(&self) -> bool {
        self.heat.bounded
    }

    /// Masse volumique à la température `t` (kg/m³) ; `nominal` sans gaz.
    pub(crate) fn density(&self, t: f64, nominal: f64) -> f64 {
        if self.heat.is_gas() {
            self.pressure / (self.constant * t)
        } else {
            nominal
        }
    }

    /// `ρ c` à la température `t`, en J/(m³·K).
    pub(crate) fn volumetric(&self, t: f64) -> f64 {
        if self.heat.is_gas() {
            self.pressure * self.heat.capacity / (self.constant * t)
        } else {
            self.volumetric
        }
    }

    /// Conductivité à la température `t`, en W/(m·K).
    pub(crate) fn conductivity(&self, t: f64) -> f64 {
        self.heat.conductivity * self.heat.scale(t)
    }

    /// `(γ − 1) / γ`, où `γ` est le rapport des chaleurs massiques.
    pub(crate) fn stiffness(&self) -> f64 {
        self.constant / self.heat.capacity
    }

    /// Chaleur reçue par la maille `i` (W/m³), par conduction et chauffage. `eddies` :
    /// viscosité turbulente dynamique par maille et Prandtl turbulent.
    pub(crate) fn power(
        &self,
        grid: &Links,
        t: &[f64],
        eddies: Option<(&[f64], f64)>,
        passes: impl Fn(usize, usize) -> f64,
        i: usize,
    ) -> f64 {
        let k = |t: f64| self.conductivity(t);
        let mut sum = self.source.get(i).copied().unwrap_or(0.0) * self.volumetric;
        for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
            let h = grid.spacing[a];
            for high in [false, true] {
                let entering = match grid.neighbor(i, a, high) {
                    Some(j) => {
                        let mut mean = 0.5 * (k(t[i]) + k(t[j]));
                        if let Some((viscosity, prandtl)) = eddies {
                            mean +=
                                self.heat.capacity * 0.5 * (viscosity[i] + viscosity[j]) / prandtl;
                        }
                        mean * (t[j] - t[i]) / h * passes(a, if high { j } else { i })
                    }
                    None => match self.heat.walls[a][usize::from(high)] {
                        ThermalWall::Insulated => 0.0,
                        ThermalWall::Temperature(wall) => 2.0 * k(wall) * (wall - t[i]) / h,
                        ThermalWall::Flux(power) => power,
                    },
                };
                sum += entering / h;
            }
        }
        sum
    }

    /// `−u·∇f` dans la maille `i`, même si la vitesse a une divergence. `at_wall` donne `f`
    /// contre une paroi de température connue ; `None` : la valeur de la maille voisine.
    pub(crate) fn carry(
        &self,
        grid: &Links,
        velocity: &Faces,
        f: &[f64],
        at_wall: impl Fn(f64) -> Option<f64>,
        i: usize,
    ) -> f64 {
        (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .map(|a| {
                let entering = |high: bool| {
                    let Some(other) = grid.neighbor(i, a, high) else {
                        return 0.0;
                    };
                    let (j, k) = if high { (i, other) } else { (other, i) };
                    let u = velocity[a][k];
                    let gain = u * (self.carried(grid, u, f, a, [j, k], &at_wall) - f[i]);
                    if high { -gain } else { gain }
                };
                (entering(false) + entering(true)) / grid.spacing[a]
            })
            .sum()
    }

    /// Dérivée de l'étage courant. `eddies` : diffusivité turbulente par maille.
    pub(crate) fn compute_rate(
        &mut self,
        compute: &Compute,
        grid: &Links,
        velocity: &Faces,
        eddies: Option<(&[f64], f64)>,
    ) {
        let mut rate = std::mem::take(&mut self.rate);
        compute.for_each_mut(&mut rate, |i, r| {
            let source = self.source.get(i).copied().unwrap_or(0.0);
            *r = source
                + (0..3)
                    .filter(|&a| !grid.is_invariant(a))
                    .map(|a| {
                        let flux = |high| self.flux(grid, velocity, eddies, a, i, high);
                        (flux(false) - flux(true)) / grid.spacing[a]
                    })
                    .sum::<f64>();
        });
        self.rate = rate;
    }

    /// Flux de température (K·m/s) vers les grandes coordonnées, à la face haute ou
    /// basse de la maille.
    fn flux(
        &self,
        grid: &Links,
        velocity: &Faces,
        eddies: Option<(&[f64], f64)>,
        a: usize,
        i: usize,
        high: bool,
    ) -> f64 {
        let t = &self.stage;
        let Some(other) = grid.neighbor(i, a, high) else {
            return self.wall_flux(grid, t, a, i, high);
        };
        // `j` avant la face, `k` après ; la vitesse est rangée à la face basse de `k`.
        let (j, k) = if high { (i, other) } else { (other, i) };
        let u = velocity[a][k];
        let mut kappa = self.diffusivity();
        if let Some((viscosity, prandtl)) = eddies {
            kappa += 0.5 * (viscosity[j] + viscosity[k]) / prandtl;
        }
        u * self.carried(grid, u, t, a, [j, k], Some) - kappa * (t[k] - t[j]) / grid.spacing[a]
    }

    /// Valeur de `f` emportée à la vitesse `u` entre les mailles `j` et `k = j + 1`.
    fn carried(
        &self,
        grid: &Links,
        u: f64,
        f: &[f64],
        a: usize,
        [j, k]: [usize; 2],
        at_wall: impl Fn(f64) -> Option<f64>,
    ) -> f64 {
        if !self.heat.bounded {
            return 0.5 * (f[j] + f[k]);
        }
        let (up, down) = if u >= 0.0 { (j, k) } else { (k, j) };
        let step = f[down] - f[up];
        let behind = match grid.neighbor(up, a, u < 0.0) {
            Some(l) => f[up] - f[l],
            None => match self.heat.walls[a][usize::from(u < 0.0)] {
                ThermalWall::Temperature(wall) => {
                    at_wall(wall).map_or(0.0, |wall| 2.0 * (f[up] - wall))
                }
                _ => 0.0,
            },
        };
        f[up] + koren(behind, step)
    }

    fn wall_flux(&self, grid: &Links, t: &[f64], a: usize, i: usize, high: bool) -> f64 {
        let entering = match self.heat.walls[a][usize::from(high)] {
            ThermalWall::Insulated => 0.0,
            ThermalWall::Temperature(wall) => {
                2.0 * self.diffusivity() * self.heat.scale(wall) * (wall - t[i]) / grid.spacing[a]
            }
            ThermalWall::Flux(power) => power / self.volumetric,
        };
        if high { -entering } else { entering }
    }

    /// Chaleur que les deux parois de l'axe donnent au fluide, en W.
    pub(crate) fn wall_heat(&self, grid: &Links, a: usize) -> [f64; 2] {
        let area = grid.cell_volume() / grid.spacing[a];
        [false, true].map(|high| {
            let sum: f64 = (0..grid.len())
                .filter(|&i| grid.neighbor(i, a, high).is_none())
                .map(|i| self.wall_flux(grid, &self.temperature, a, i, high))
                .sum();
            sum * area * self.volumetric * if high { -1.0 } else { 1.0 }
        })
    }
}

/// Correction du décentrement amont : `ψ(θ) step`, avec `θ = behind / step` et
/// `ψ = max(0, min(1, 1/3 + θ/6, θ))`.
fn koren(behind: f64, step: f64) -> f64 {
    if behind * step <= 0.0 {
        return 0.0;
    }
    let size = step
        .abs()
        .min(step.abs() / 3.0 + behind.abs() / 6.0)
        .min(behind.abs());
    size.copysign(step)
}
