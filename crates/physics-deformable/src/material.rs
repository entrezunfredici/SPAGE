//! Matériau élastique linéaire isotrope.

use crate::{Curve, DeformableError};

/// Propriétés thermiques d'un matériau isotrope.
///
/// Chaque propriété est une valeur constante, ou une [`Curve`] de la température
/// (la valeur constante donnée à la construction sert alors de repli et de valeur
/// de référence : `conductivity()` etc. rendent toujours la valeur constante).
#[derive(Debug, Clone, PartialEq)]
pub struct Thermal {
    conductivity: f64,
    specific_heat: f64,
    expansion: f64,
    conductivity_curve: Option<Curve>,
    specific_heat_curve: Option<Curve>,
    expansion_curve: Option<Curve>,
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
            conductivity_curve: None,
            specific_heat_curve: None,
            expansion_curve: None,
        })
    }

    /// Conductivité `k(T)` (W/m/K, valeurs `> 0`) à la place de la constante.
    pub fn with_conductivity_curve(mut self, curve: Curve) -> Result<Self, DeformableError> {
        if !curve.positive() {
            return Err(DeformableError::InvalidMaterial(
                "la conductivité doit rester strictement positive",
            ));
        }
        self.conductivity_curve = Some(curve);
        Ok(self)
    }

    /// Chaleur massique `c(T)` (J/kg/K, valeurs `> 0`) à la place de la constante.
    pub fn with_specific_heat_curve(mut self, curve: Curve) -> Result<Self, DeformableError> {
        if !curve.positive() {
            return Err(DeformableError::InvalidMaterial(
                "la chaleur massique doit rester strictement positive",
            ));
        }
        self.specific_heat_curve = Some(curve);
        Ok(self)
    }

    /// Coefficient de dilatation **tangent** `α(T) = dε/dT` (1/K) à la place de la
    /// constante : la déformation thermique est `ε(T) = ∫ α dθ` depuis la
    /// température de référence (voir [`Self::thermal_strain`]).
    pub fn with_expansion_curve(mut self, curve: Curve) -> Self {
        self.expansion_curve = Some(curve);
        self
    }

    /// Conductivité à la température `t` (K).
    pub fn conductivity_at(&self, t: f64) -> f64 {
        self.conductivity_curve
            .as_ref()
            .map_or(self.conductivity, |c| c.value(t))
    }

    /// Chaleur massique à la température `t` (K).
    pub fn specific_heat_at(&self, t: f64) -> f64 {
        self.specific_heat_curve
            .as_ref()
            .map_or(self.specific_heat, |c| c.value(t))
    }

    /// Vrai si la conductivité ou la chaleur massique dépend de la température.
    pub fn varies_in_conduction(&self) -> bool {
        self.conductivity_curve.is_some() || self.specific_heat_curve.is_some()
    }

    /// Chaleur massique intégrée `∫_a^b c(θ) dθ` (J/kg) : variation de l'enthalpie
    /// massique entre `a` et `b` (K).
    pub fn enthalpy_change(&self, a: f64, b: f64) -> f64 {
        self.specific_heat_curve
            .as_ref()
            .map_or(self.specific_heat * (b - a), |c| c.integral(a, b))
    }

    /// Déformation thermique linéique `ε = ∫_{T_ref}^{T} α(θ) dθ` à la température
    /// `t`, pour la température de référence `reference` (K) où le corps est sans
    /// déformation thermique. Avec `α` constant : `α (T − T_ref)`.
    pub fn thermal_strain(&self, t: f64, reference: f64) -> f64 {
        self.expansion_curve
            .as_ref()
            .map_or(self.expansion * (t - reference), |c| {
                c.integral(reference, t)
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
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    young: f64,
    poisson: f64,
    density: f64,
    thermal: Option<Thermal>,
    young_factor: Option<Curve>,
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
            young_factor: None,
        })
    }

    /// Ajoute les propriétés thermiques (conduction et dilatation).
    pub fn with_thermal(mut self, thermal: Thermal) -> Self {
        self.thermal = Some(thermal);
        self
    }

    /// Le module de Young varie avec la température : `E(T) = E · f(T)`, `f` étant le
    /// **facteur de réduction** donné par `curve` (sans dimension, `> 0`, `1` à la
    /// température de référence), `ν` restant constant. Convention des tables
    /// d'acier de l'Eurocode 3 (EN 1993-1-2, facteur `k_E,θ`).
    pub fn with_young_factor(mut self, curve: Curve) -> Result<Self, DeformableError> {
        if !curve.positive() {
            return Err(DeformableError::InvalidMaterial(
                "le facteur de réduction du module doit rester strictement positif",
            ));
        }
        self.young_factor = Some(curve);
        Ok(self)
    }

    /// Facteur `f(T)` du module de Young à la température `t` (K) ; `1` sans courbe.
    pub fn young_factor_at(&self, t: f64) -> f64 {
        self.young_factor.as_ref().map_or(1.0, |c| c.value(t))
    }

    /// Vrai si le module dépend de la température.
    pub fn young_varies(&self) -> bool {
        self.young_factor.is_some()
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
