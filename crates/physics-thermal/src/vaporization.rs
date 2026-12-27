//! Ébullition autour d'une pression donnée.

use crate::{Substance, ThermalError};

/// Constante des gaz parfaits, en J/(mol·K) (CODATA 2018).
const GAS_CONSTANT: f64 = 8.314_462_618;

/// Ébullition d'une substance près d'une pression : chaleur d'ébullition constante, et
/// vapeur parfaite (Clausius-Clapeyron). Voir
/// `.agents/knowledge/physics/thermodynamics/boiling-liquid.md`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vaporization {
    /// Pression (Pa) et température (K) de référence.
    pressure: f64,
    temperature: f64,
    /// En J/kg.
    heat: f64,
    /// Constante de la vapeur, en J/(kg·K).
    gas: f64,
}

impl Vaporization {
    /// Pression au-dessus du liquide, en Pa.
    pub fn pressure(&self) -> f64 {
        self.pressure
    }

    /// Chaleur d'ébullition, en J/kg.
    pub fn heat(&self) -> f64 {
        self.heat
    }

    /// Température d'ébullition (K) sous la pression `p` (Pa), proche de la référence.
    pub fn temperature(&self, p: f64) -> f64 {
        let shift = self.gas / self.heat * (p / self.pressure).ln();
        1.0 / (1.0 / self.temperature - shift)
    }

    /// Masse volumique (kg/m³) de la vapeur qui bout sous la pression `p` (Pa).
    pub fn vapor_density(&self, p: f64) -> f64 {
        p / (self.gas * self.temperature(p))
    }
}

impl Substance {
    /// Ébullition près de la pression `p` (Pa) ; refusée là où la substance ne bout pas.
    pub fn vaporization(&self, p: f64) -> Result<Vaporization, ThermalError> {
        let temperature = (self.boiling_temperature(p)?).ok_or(ThermalError::OutOfRange)?;
        Ok(Vaporization {
            pressure: p,
            temperature,
            heat: self.vaporization_heat(temperature),
            gas: GAS_CONSTANT / self.molar_mass(),
        })
    }
}
