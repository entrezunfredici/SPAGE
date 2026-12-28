//! Solide chauffé par sa surface, qui peut s'y changer en gaz combustible. Voir
//! `.agents/knowledge/physics/chemistry/fire.md`.

use crate::ThermalError;

/// Constante de Stefan-Boltzmann, en W/(m²·K⁴).
const STEFAN: f64 = 5.670_374e-8;
/// Épaisseur de la première couche (m) et rapport d'une couche à la suivante.
const FIRST: f64 = 2e-4;
const GROWTH: f64 = 1.6;

/// Ce qui entoure une surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Surroundings {
    /// Température du gaz au contact (K), et échange avec lui en W/(m²·K).
    pub gas: f64,
    /// Échange avec le gaz, en W/(m²·K).
    pub exchange: f64,
    /// Rayonnement absorbé, en plus de celui des murs (W/m²).
    pub absorbed: f64,
    /// Température des murs (K) et émissivité de la surface.
    pub room: f64,
    /// Émissivité de la surface.
    pub emissivity: f64,
}

/// Température d'un solide sous sa surface : conduction dans des couches de plus en plus
/// épaisses, jusqu'au milieu de la pièce, que la chaleur ne traverse pas.
#[derive(Debug, Clone, PartialEq)]
pub struct Skin {
    /// Conductivité (W/(m·K)), et `ρ c` en J/(m³·K).
    conductivity: f64,
    volumetric: f64,
    widths: Vec<f64>,
    temperatures: Vec<f64>,
    /// Température (K) où la surface se change en gaz, et chaleur que cela prend (J/kg).
    pyrolysis: Option<[f64; 2]>,
}

impl Skin {
    /// Solide de conductivité `conductivity` (W/(m·K)), de masse volumique `density` (kg/m³)
    /// et de chaleur massique `capacity` (J/(kg·K)), à `temperature` (K). `depth` : distance
    /// de la surface au milieu, en m.
    pub fn new(
        conductivity: f64,
        density: f64,
        capacity: f64,
        depth: f64,
        temperature: f64,
    ) -> Result<Self, ThermalError> {
        let values = [conductivity, density, capacity, depth, temperature];
        if values.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
            return Err(ThermalError::InvalidInput(
                "propriétés du solide strictement positives",
            ));
        }
        let mut widths = Vec::new();
        let (mut left, mut next) = (depth, FIRST);
        while left > next * (1.0 + GROWTH) {
            widths.push(next);
            left -= next;
            next *= GROWTH;
        }
        widths.push(left);
        Ok(Self {
            conductivity,
            volumetric: density * capacity,
            temperatures: vec![temperature; widths.len()],
            widths,
            pyrolysis: None,
        })
    }

    /// À `temperature` (K), la surface se change en gaz au lieu de chauffer davantage, en
    /// prenant `heat` (J/kg).
    pub fn with_pyrolysis(mut self, temperature: f64, heat: f64) -> Result<Self, ThermalError> {
        if !(temperature.is_finite() && temperature > 0.0 && heat.is_finite() && heat > 0.0) {
            return Err(ThermalError::InvalidInput(
                "température et chaleur de pyrolyse strictement positives",
            ));
        }
        self.pyrolysis = Some([temperature, heat]);
        Ok(self)
    }

    /// Température de la surface, en K.
    pub fn surface(&self) -> f64 {
        self.temperatures[0]
    }

    /// Chaleur contenue sous 1 m² de surface, en J, à partir de 0 K.
    pub fn heat(&self) -> f64 {
        (self.widths.iter().zip(&self.temperatures))
            .map(|(w, t)| self.volumetric * w * t)
            .sum()
    }

    /// Avance de `dt` (s) : un pas d'Euler implicite, rayonnement linéarisé. Rend la masse
    /// changée en gaz, en kg par m² de surface.
    pub fn advance(&mut self, around: &Surroundings, dt: f64) -> Result<f64, ThermalError> {
        let n = self.widths.len();
        let hot = self.temperatures[0];
        let glow = around.emissivity * STEFAN;
        let slope = 4.0 * glow * hot.powi(3);
        // Flux net : `gain − loss · T`.
        let loss = around.exchange + slope;
        let gain = around.absorbed
            + around.exchange * around.gas
            + glow * (around.room.powi(4) - hot.powi(4))
            + slope * hot;
        if !(gain.is_finite() && loss.is_finite() && dt.is_finite() && dt > 0.0) {
            return Err(ThermalError::InvalidInput("milieu fini et pas positif"));
        }
        // Le long des couches : élimination de haut en bas, puis remontée.
        let link = |i: usize| 2.0 * self.conductivity / (self.widths[i] + self.widths[i + 1]);
        let mut ratio = vec![0.0; n];
        let mut value = vec![0.0; n];
        for i in 0..n {
            let store = self.volumetric * self.widths[i] / dt;
            let up = if i > 0 { link(i - 1) } else { 0.0 };
            let down = if i + 1 < n { link(i) } else { 0.0 };
            let mut pivot = store + up + down;
            let mut known = store * self.temperatures[i];
            if i == 0 {
                pivot += loss;
                known += gain;
            } else {
                pivot -= up * ratio[i - 1];
                known += up * value[i - 1];
            }
            ratio[i] = down / pivot;
            value[i] = known / pivot;
        }
        for i in (0..n).rev() {
            let below = if i + 1 < n {
                ratio[i] * self.temperatures[i + 1]
            } else {
                0.0
            };
            self.temperatures[i] = value[i] + below;
        }
        let Some([limit, heat]) = self.pyrolysis else {
            return Ok(0.0);
        };
        let excess = (self.temperatures[0] - limit).max(0.0);
        self.temperatures[0] -= excess;
        Ok(self.volumetric * self.widths[0] * excess / heat)
    }
}
