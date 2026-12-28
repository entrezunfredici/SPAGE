//! Réaction équilibrée entre espèces.

use crate::{ChemistryError, Element, GAS_CONSTANT, Species};

/// Réaction dont le bilan des atomes est vérifié.
#[derive(Debug, Clone, PartialEq)]
pub struct Reaction {
    /// Moles formées par mole d'avancement ; négatives pour ce qui est consommé.
    terms: Vec<(Species, f64)>,
}

impl Reaction {
    /// `consumed` donne `formed`, chacun avec son nombre de moles. Refusée si un atome
    /// apparaît ou disparaît.
    pub fn new(
        consumed: &[(Species, f64)],
        formed: &[(Species, f64)],
    ) -> Result<Self, ChemistryError> {
        if consumed.is_empty() || formed.is_empty() {
            return Err(ChemistryError::InvalidInput("espèces des deux côtés"));
        }
        if (consumed.iter().chain(formed)).any(|(_, n)| !(n.is_finite() && *n > 0.0)) {
            return Err(ChemistryError::InvalidInput(
                "nombres de moles strictement positifs",
            ));
        }
        let mut terms: Vec<(Species, f64)> = Vec::new();
        for (species, n) in (consumed.iter().map(|(s, n)| (*s, -n))).chain(formed.iter().copied()) {
            if terms.iter().any(|(s, _)| *s == species) {
                return Err(ChemistryError::InvalidInput("chaque espèce une seule fois"));
            }
            terms.push((species, n));
        }
        for element in Element::GASES {
            let count = |(s, n): &(Species, f64)| f64::from(s.atoms(element)) * n;
            let size: f64 = terms.iter().map(|t| count(t).abs()).sum();
            if terms.iter().map(count).sum::<f64>().abs() > 1e-9 * size {
                return Err(ChemistryError::Unbalanced);
            }
        }
        Ok(Self { terms })
    }

    /// Combustion complète d'une mole de `fuel`, fait de carbone, d'hydrogène et d'oxygène,
    /// en dioxyde de carbone et en vapeur d'eau.
    pub fn combustion(fuel: Species) -> Result<Self, ChemistryError> {
        let [c, h, o, n] = Element::GASES.map(|e| f64::from(fuel.atoms(e)));
        let oxygen = c + 0.25 * h - 0.5 * o;
        if n > 0.0 || oxygen <= 0.0 {
            return Err(ChemistryError::InvalidInput(
                "combustible de carbone et d'hydrogène",
            ));
        }
        let formed: Vec<_> = [(Species::carbon_dioxide(), c), (Species::water(), 0.5 * h)]
            .into_iter()
            .filter(|(_, n)| *n > 0.0)
            .collect();
        Self::new(&[(fuel, 1.0), (Species::oxygen(), oxygen)], &formed)
    }

    /// Moles formées (positives) ou consommées (négatives) par mole d'avancement.
    pub fn terms(&self) -> &[(Species, f64)] {
        &self.terms
    }

    fn total(&self, of: impl Fn(&Species) -> f64) -> f64 {
        self.terms.iter().map(|(s, n)| n * of(s)).sum()
    }

    /// Chaleur dégagée à la température `t`, pression constante, en J par mole
    /// d'avancement ; négative si la réaction en absorbe.
    pub fn heat(&self, t: f64) -> f64 {
        -self.total(|s| s.enthalpy(t))
    }

    /// Constante d'équilibre à `t`, pour des pressions partielles en atmosphères.
    pub fn equilibrium_constant(&self, t: f64) -> f64 {
        (-self.total(|s| s.gibbs(t)) / (GAS_CONSTANT * t)).exp()
    }

    /// Chaleur dégagée par kilogramme de la première espèce consommée, à 298,15 K (J/kg) :
    /// pour une combustion, le pouvoir calorifique inférieur.
    pub fn heating_value(&self) -> f64 {
        let (fuel, n) = &self.terms[0];
        self.heat(298.15) / (-n * fuel.molar_mass())
    }

    /// Masse de `species` consommée par kilogramme de la première espèce consommée.
    pub fn needs(&self, species: Species) -> f64 {
        let (fuel, n) = &self.terms[0];
        (self.terms.iter())
            .find(|(s, _)| *s == species)
            .map_or(0.0, |(s, m)| {
                (m * s.molar_mass() / (n * fuel.molar_mass())).max(0.0)
            })
    }
}
