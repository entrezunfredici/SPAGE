//! Matériau élastique linéaire isotrope.

use crate::DeformableError;

/// Propriétés thermiques d'un matériau isotrope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thermal {
    conductivity: f64,
    specific_heat: f64,
    expansion: f64,
}

impl Thermal {
    /// Conductivité `k` (W/m/K, `> 0`), chaleur massique `c` (J/kg/K, `> 0`) et
    /// coefficient de dilatation linéaire `α` (1/K, fini).
    pub fn new(
        conductivity: f64,
        specific_heat: f64,
        expansion: f64,
    ) -> Result<Self, DeformableError> {
        if !(conductivity.is_finite() && conductivity > 0.0) {
            return Err(DeformableError::InvalidMaterial(
                "la conductivité doit être finie et strictement positive",
            ));
        }
        if !(specific_heat.is_finite() && specific_heat > 0.0) {
            return Err(DeformableError::InvalidMaterial(
                "la chaleur massique doit être finie et strictement positive",
            ));
        }
        if !expansion.is_finite() {
            return Err(DeformableError::InvalidMaterial(
                "le coefficient de dilatation doit être fini",
            ));
        }
        Ok(Self {
            conductivity,
            specific_heat,
            expansion,
        })
    }

    /// Conductivité thermique `k` (W/m/K).
    pub fn conductivity(&self) -> f64 {
        self.conductivity
    }

    /// Chaleur massique `c` (J/kg/K).
    pub fn specific_heat(&self) -> f64 {
        self.specific_heat
    }

    /// Coefficient de dilatation linéaire `α` (1/K).
    pub fn expansion(&self) -> f64 {
        self.expansion
    }
}

/// Matériau élastique isotrope.
///
/// Paramètres de Lamé (Sifakis et Barbič 2012, §3.2) :
/// `μ = E / (2 (1 + ν))` et `λ = E ν / ((1 + ν)(1 − 2ν))`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    young: f64,
    poisson: f64,
    density: f64,
    thermal: Option<Thermal>,
}

impl Material {
    /// Module de Young `young` (Pa, `> 0`), coefficient de Poisson `poisson`
    /// (`−1 < ν < 0,5`) et masse volumique `density` (kg/m³, `> 0`).
    pub fn new(young: f64, poisson: f64, density: f64) -> Result<Self, DeformableError> {
        if !(young.is_finite() && young > 0.0) {
            return Err(DeformableError::InvalidMaterial(
                "le module de Young doit être fini et strictement positif",
            ));
        }
        if !(poisson.is_finite() && poisson > -1.0 && poisson < 0.5) {
            return Err(DeformableError::InvalidMaterial(
                "le coefficient de Poisson doit être dans ]-1 ; 0,5[",
            ));
        }
        if !(density.is_finite() && density > 0.0) {
            return Err(DeformableError::InvalidMaterial(
                "la masse volumique doit être finie et strictement positive",
            ));
        }
        Ok(Self {
            young,
            poisson,
            density,
            thermal: None,
        })
    }

    /// Ajoute les propriétés thermiques (conduction et dilatation).
    pub fn with_thermal(mut self, thermal: Thermal) -> Self {
        self.thermal = Some(thermal);
        self
    }

    /// Propriétés thermiques, s'il y en a.
    pub fn thermal(&self) -> Option<&Thermal> {
        self.thermal.as_ref()
    }

    /// Module de Young (Pa).
    pub fn young(&self) -> f64 {
        self.young
    }

    /// Coefficient de Poisson.
    pub fn poisson(&self) -> f64 {
        self.poisson
    }

    /// Masse volumique (kg/m³).
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Premier coefficient de Lamé `μ` (Pa), module de cisaillement.
    pub fn mu(&self) -> f64 {
        self.young / (2.0 * (1.0 + self.poisson))
    }

    /// Second coefficient de Lamé `λ` (Pa).
    pub fn lambda(&self) -> f64 {
        self.young * self.poisson / ((1.0 + self.poisson) * (1.0 - 2.0 * self.poisson))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lame_coefficients_match_the_textbook_values() {
        // Acier : E = 210 GPa, ν = 0,3 → μ = 80,77 GPa, λ = 121,15 GPa.
        let steel = Material::new(210e9, 0.3, 7850.0).unwrap();
        assert!((steel.mu() - 210e9 / 2.6).abs() <= 1.0);
        assert!((steel.lambda() - 210e9 * 0.3 / (1.3 * 0.4)).abs() <= 1.0);
        // E = μ (3 λ + 2 μ) / (λ + μ).
        let (mu, lambda) = (steel.mu(), steel.lambda());
        let young = mu * (3.0 * lambda + 2.0 * mu) / (lambda + mu);
        assert!((young - 210e9).abs() <= 1e-3 * 210e9 * 1e-9 + 1.0);
    }

    #[test]
    fn invalid_parameters_are_refused() {
        assert!(Material::new(0.0, 0.3, 1.0).is_err());
        assert!(Material::new(1e9, 0.5, 1.0).is_err());
        assert!(Material::new(1e9, -1.0, 1.0).is_err());
        assert!(Material::new(1e9, 0.3, 0.0).is_err());
        assert!(Material::new(f64::NAN, 0.3, 1.0).is_err());
    }
}
