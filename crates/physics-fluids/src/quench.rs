//! Chaleur qu'une paroi plus chaude que l'ébullition donne à l'eau, selon le régime des
//! bulles. Voir `.agents/knowledge/physics/thermodynamics/quenching.md`.

use physics_thermal::{Substance, ThermalError, Vaporization};

use crate::melt::STEFAN_BOLTZMANN;

/// Coefficient de Rohsenow entre l'eau et le métal.
const SURFACE: f64 = 0.013;
/// Émissivité d'un acier oxydé (Liu et Theofanous 1996).
const EMISSIVITY: f64 = 0.8;
/// Écart (K) à l'ébullition où le film cesse, dans l'eau bouillante ; ce qu'y ajoute chaque
/// degré d'eau plus froide ; et le plus grand.
const COLLAPSE: [f64; 3] = [130.0, 10.0, 200.0];
/// Plus petit écart (K) traité comme une ébullition.
const LEAST: f64 = 1e-3;

/// Ébullition de l'eau sur un corps chaud : bulles, flux critique, puis film de vapeur qui
/// isole. Remplace la conduction dès qu'elle donne plus.
#[derive(Debug, Clone, Copy)]
pub struct Quench {
    vaporization: Vaporization,
    pressure: f64,
    /// Pesanteur, en m/s².
    gravity: f64,
    /// Eau à l'ébullition : kg/m³, Pa·s, J/(kg·K), W/(m·K), N/m.
    density: f64,
    viscosity: f64,
    capacity: f64,
    conductivity: f64,
    tension: f64,
}

impl Quench {
    /// Eau sous une pression `pressure` (Pa) proche d'une atmosphère et une pesanteur de
    /// `gravity` m/s².
    pub fn water(pressure: f64, gravity: f64) -> Result<Self, ThermalError> {
        if !(gravity.is_finite() && gravity > 0.0) {
            return Err(ThermalError::OutOfRange);
        }
        Ok(Self {
            vaporization: Substance::water().vaporization(pressure)?,
            pressure,
            gravity,
            density: 958.4,
            viscosity: 2.8e-4,
            capacity: 4216.0,
            conductivity: 0.68,
            tension: 0.0589,
        })
    }

    /// Température d'ébullition, en K.
    pub fn boiling_temperature(&self) -> f64 {
        self.vaporization.temperature(self.pressure)
    }

    /// Flux (W/m²) d'une surface plus chaude que l'ébullition de `over` K, sur un corps de
    /// diamètre `diameter` (m), dans une eau plus froide que l'ébullition de `below` K.
    pub fn flux(&self, over: f64, diameter: f64, below: f64) -> f64 {
        if over <= LEAST {
            return 0.0;
        }
        let peak = self.critical_flux();
        let bubbles = self.bubbles(1.0);
        let most = (peak / bubbles).cbrt();
        if over <= most {
            return bubbles * over.powi(3);
        }
        let [base, slope, limit] = COLLAPSE;
        let collapse = (base + slope * below.max(0.0)).min(limit);
        if over >= collapse {
            return self.film(over, diameter) + self.radiation(over);
        }
        // Transition : une droite entre les logarithmes.
        let least = self.film(collapse, diameter) + self.radiation(collapse);
        let share = (over / most).ln() / (collapse / most).ln();
        peak * (least / peak).powf(share)
    }

    /// Flux le plus grand avant que la vapeur n'isole la surface (Zuber), en W/m².
    pub fn critical_flux(&self) -> f64 {
        let vapor = self.vaporization.vapor_density(self.pressure);
        let lift = self.tension * self.gravity * (self.density - vapor);
        0.131 * self.vaporization.heat() * vapor.sqrt() * lift.powf(0.25)
    }

    /// Bulles qui se détachent (Rohsenow).
    fn bubbles(&self, over: f64) -> f64 {
        let vapor = self.vaporization.vapor_density(self.pressure);
        let heat = self.vaporization.heat();
        let prandtl = self.viscosity * self.capacity / self.conductivity;
        let step = (self.gravity * (self.density - vapor) / self.tension).sqrt();
        let ratio = self.capacity * over / (SURFACE * heat * prandtl);
        self.viscosity * heat * step * ratio.powi(3)
    }

    /// Film de vapeur autour d'une boule (Liu et Theofanous), sans le rayonnement.
    pub fn film(&self, over: f64, diameter: f64) -> f64 {
        /// Vapeur surchauffée, en J/(kg·K).
        const CAPACITY: f64 = 2060.0;
        let mean = self.boiling_temperature() + 0.5 * over;
        let boiling = self.boiling_temperature();
        let density = self.vaporization.vapor_density(self.pressure) * boiling / mean;
        let (viscosity, conductivity) = (steam_viscosity(mean), steam_conductivity(mean));
        let heat = self.vaporization.heat() + 0.5 * CAPACITY * over;
        // (Ar/Sp')^¼ / d, simplifié.
        let drive = self.gravity * (self.density - density) * density * heat;
        let resist = viscosity * conductivity * over * diameter;
        0.64 * conductivity * over * (drive / resist).powf(0.25)
    }

    fn radiation(&self, over: f64) -> f64 {
        let cold = self.boiling_temperature();
        EMISSIVITY * STEFAN_BOLTZMANN * ((cold + over).powi(4) - cold.powi(4))
    }

    /// Surface d'un corps de température moyenne `mean` (K) et flux qui en sort (W/m²),
    /// quand la chaleur traverse le corps avec la conductance `through` (W/(m²·K)).
    /// Le régime est celui d'un corps qui refroidit : le film dure tant qu'il peut.
    pub(crate) fn surface(&self, mean: f64, through: f64, diameter: f64, below: f64) -> (f64, f64) {
        const STEPS: usize = 200;
        const HALVINGS: usize = 40;
        let boiling = self.boiling_temperature();
        let flux = |t: f64| self.flux(t - boiling, diameter, below);
        if mean <= boiling || !through.is_finite() {
            return (mean, flux(mean));
        }
        // Positif tant que le corps n'amène pas assez à sa surface.
        let short = |t: f64| flux(t) - through * (mean - t);
        let step = (mean - boiling) / STEPS as f64;
        let first = (1..=STEPS).find(|&k| short(mean - k as f64 * step) <= 0.0);
        let k = first.unwrap_or(STEPS) as f64;
        let (mut low, mut high) = (mean - k * step, mean - (k - 1.0) * step);
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if short(middle) > 0.0 {
                high = middle;
            } else {
                low = middle;
            }
        }
        (low, through * (mean - low))
    }
}

/// Viscosité (Pa·s) de la vapeur peu dense à `t` K (IAPWS R12-08, équation 11).
fn steam_viscosity(t: f64) -> f64 {
    const H: [f64; 4] = [1.677_52, 2.204_62, 0.636_656_4, -0.241_605];
    1e-4 * dilute(t, &H)
}

/// Conductivité (W/(m·K)) de la vapeur peu dense à `t` K (IAPWS R15-11, équation 16).
fn steam_conductivity(t: f64) -> f64 {
    const L: [f64; 5] = [
        2.443_221e-3,
        1.323_095e-2,
        6.770_357e-3,
        -3.454_586e-3,
        4.096_266e-4,
    ];
    1e-3 * dilute(t, &L)
}

fn dilute(t: f64, factors: &[f64]) -> f64 {
    let ratio = t / 647.096;
    let sum = (factors.iter().rev()).fold(0.0, |sum, factor| sum / ratio + factor);
    ratio.sqrt() / sum
}
