//! Réaction quelconque entre des solides, des corps dissous, des gaz et l'eau.

use crate::{ChemistryError, Compound, Element, GAS_CONSTANT};

/// Somme sur les termes d'une réaction.
pub(crate) fn total(terms: &[(Compound, f64)], of: impl Fn(&Compound) -> f64) -> f64 {
    terms.iter().map(|(c, n)| n * of(c)).sum()
}

/// Ajoute `n` moles de `compound`, sans garder un total nul.
pub(crate) fn add(terms: &mut Vec<(Compound, f64)>, compound: Compound, n: f64) {
    match terms.iter_mut().find(|(c, _)| *c == compound) {
        Some(term) => term.1 += n,
        None => terms.push((compound, n)),
    }
    terms.retain(|(_, n)| *n != 0.0);
}

/// Réaction dont le bilan des atomes et des charges est vérifié. Elle peut aller dans les
/// deux sens.
#[derive(Debug, Clone, PartialEq)]
pub struct Change {
    /// Moles formées par mole d'avancement ; négatives pour ce qui est consommé.
    terms: Vec<(Compound, f64)>,
}

impl Change {
    /// `consumed` donne `formed`, chacun avec son nombre de moles. Refusée si un atome ou une
    /// charge apparaît ou disparaît.
    pub fn new(
        consumed: &[(Compound, f64)],
        formed: &[(Compound, f64)],
    ) -> Result<Self, ChemistryError> {
        if (consumed.iter().chain(formed)).any(|(_, n)| !(n.is_finite() && *n > 0.0)) {
            return Err(ChemistryError::InvalidInput(
                "nombres de moles strictement positifs",
            ));
        }
        let mut terms = Vec::new();
        for (compound, n) in (consumed.iter().map(|(c, n)| (*c, -n))).chain(formed.iter().copied())
        {
            add(&mut terms, compound, n);
        }
        if terms.is_empty() {
            return Err(ChemistryError::InvalidInput(
                "une réaction qui change quelque chose",
            ));
        }
        let elements: Vec<Element> = terms.iter().flat_map(|(c, _)| c.elements()).collect();
        let balanced = |of: &dyn Fn(&Compound) -> f64| {
            let size: f64 = terms.iter().map(|(c, n)| (n * of(c)).abs()).sum();
            total(&terms, of).abs() <= 1e-9 * size
        };
        if !balanced(&|c| f64::from(c.charge()))
            || !(elements.into_iter()).all(|e| balanced(&|c| f64::from(c.atoms(e))))
        {
            return Err(ChemistryError::Unbalanced);
        }
        Ok(Self { terms })
    }

    /// Termes déjà équilibrés.
    pub(crate) fn from_terms(terms: Vec<(Compound, f64)>) -> Self {
        Self { terms }
    }

    /// Une mole de `metal` brûle dans l'oxygène ; `None` si son oxyde n'est pas connu.
    pub fn burning(metal: Compound) -> Option<Self> {
        let oxides = [
            (Compound::magnesium(), Compound::magnesium_oxide()),
            (Compound::aluminium(), Compound::aluminium_oxide()),
            (Compound::iron(), Compound::ferric_oxide()),
            (Compound::zinc(), Compound::zinc_oxide()),
            (Compound::copper(), Compound::copper_oxide()),
            (Compound::lithium(), Compound::lithium_oxide()),
            (Compound::sodium(), Compound::sodium_peroxide()),
        ];
        let (_, oxide) = oxides.into_iter().find(|(m, _)| *m == metal)?;
        let atoms = |e: Element| f64::from(oxide.atoms(e));
        let made = 1.0 / atoms(metal.elements().next()?);
        let oxygen = 0.5 * made * atoms(Element::Oxygen);
        Self::new(
            &[(metal, 1.0), (Compound::oxygen(), oxygen)],
            &[(oxide, made)],
        )
        .ok()
    }

    /// Moles formées (positives) ou consommées (négatives) par mole d'avancement.
    pub fn terms(&self) -> &[(Compound, f64)] {
        &self.terms
    }

    /// Chaleur dégagée, en J par mole d'avancement ; négative si la réaction en absorbe.
    pub fn heat(&self) -> f64 {
        -total(&self.terms, Compound::enthalpy)
    }

    /// Logarithme népérien de la constante d'équilibre à `t` (K).
    pub fn ln_equilibrium_constant(&self, t: f64) -> f64 {
        -total(&self.terms, |c| c.gibbs(t)) / (GAS_CONSTANT * t)
    }

    /// Équation écrite, par exemple `Ag+ + Cl- -> AgCl`.
    pub fn equation(&self) -> String {
        let side = |sign: f64| {
            (self.terms.iter())
                .filter(|(_, n)| n * sign > 0.0)
                .map(|(c, n)| match n.abs() {
                    1.0 => c.name().to_owned(),
                    n => format!("{n} {}", c.name()),
                })
                .collect::<Vec<_>>()
                .join(" + ")
        };
        format!("{} -> {}", side(-1.0), side(1.0))
    }
}
