//! Mélange de gaz parfaits et sa flamme.

use crate::{ChemistryError, Element, GAS_CONSTANT, Reaction, Species, equilibrium};

/// Moles d'azote par mole d'oxygène dans l'air ; l'argon est compté comme de l'azote.
const NITROGEN_PER_OXYGEN: f64 = 3.76;

/// Ce qui reste constant pendant qu'un mélange brûle sans échanger de chaleur.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Held {
    /// Flamme à l'air libre : le gaz se dilate.
    Pressure,
    /// Explosion dans une enceinte : la pression monte.
    Volume,
}

/// Mélange de gaz.
#[derive(Debug, Clone, PartialEq)]
pub struct Mixture {
    /// Espèces et moles.
    pub(crate) parts: Vec<(Species, f64)>,
}

impl Mixture {
    /// Espèces et leur nombre de moles.
    pub fn new(parts: &[(Species, f64)]) -> Result<Self, ChemistryError> {
        if parts.iter().any(|(_, n)| !(n.is_finite() && *n >= 0.0))
            || !parts.iter().any(|(_, n)| *n > 0.0)
        {
            return Err(ChemistryError::InvalidInput(
                "moles positives, dont une au moins non nulle",
            ));
        }
        Ok(Self {
            parts: parts.to_vec(),
        })
    }

    /// `richness` mole de combustible dans l'air qu'il faut pour en brûler une. Richesse 1 :
    /// il y a juste assez d'oxygène.
    pub fn with_air(fuel: Species, richness: f64) -> Result<Self, ChemistryError> {
        let reaction = Reaction::combustion(fuel)?;
        let oxygen: f64 = (reaction.terms().iter())
            .filter(|(s, _)| *s == Species::oxygen())
            .map(|(_, n)| -n)
            .sum();
        Self::new(&[
            (fuel, richness),
            (Species::oxygen(), oxygen),
            (Species::nitrogen(), NITROGEN_PER_OXYGEN * oxygen),
        ])
    }

    /// Espèces et moles.
    pub fn parts(&self) -> &[(Species, f64)] {
        &self.parts
    }

    /// Moles en tout.
    pub fn moles(&self) -> f64 {
        self.parts.iter().map(|(_, n)| n).sum()
    }

    /// Part des moles qui sont de cette espèce.
    pub fn share(&self, species: Species) -> f64 {
        let found: f64 = (self.parts.iter())
            .filter(|(s, _)| *s == species)
            .map(|(_, n)| n)
            .sum();
        found / self.moles()
    }

    /// Masse, en kg.
    pub fn mass(&self) -> f64 {
        self.parts.iter().map(|(s, n)| n * s.molar_mass()).sum()
    }

    /// Enthalpie, chaleurs de formation comprises, en J.
    pub fn enthalpy(&self, t: f64) -> f64 {
        self.parts.iter().map(|(s, n)| n * s.enthalpy(t)).sum()
    }

    /// Énergie interne, en J.
    pub fn internal_energy(&self, t: f64) -> f64 {
        self.enthalpy(t) - self.moles() * GAS_CONSTANT * t
    }

    /// Rapport des capacités calorifiques.
    pub fn adiabatic_index(&self, t: f64) -> f64 {
        let capacity: f64 = self.parts.iter().map(|(s, n)| n * s.capacity(t)).sum();
        capacity / (capacity - self.moles() * GAS_CONSTANT)
    }

    /// Nombre d'atomes, en moles.
    pub fn atoms(&self, element: Element) -> f64 {
        (self.parts.iter())
            .map(|(s, n)| n * f64::from(s.atoms(element)))
            .sum()
    }

    /// Mélange en équilibre chimique qui a les mêmes atomes, à `t` (K) sous `p` (Pa). Espèces
    /// permises : N₂, O₂, CO₂, CO, H₂O, H₂, OH, H, O et NO. Ni suie, ni combustible restant.
    pub fn equilibrium(&self, t: f64, p: f64) -> Result<Self, ChemistryError> {
        equilibrium::at(self, t, p)
    }

    /// Température (K), pression (Pa) et gaz brûlés quand ce mélange, à `t` et `p`, atteint
    /// l'équilibre sans échanger de chaleur.
    pub fn burn(&self, t: f64, p: f64, held: Held) -> Result<(f64, f64, Self), ChemistryError> {
        if !(t.is_finite() && t > 0.0 && p.is_finite() && p > 0.0) {
            return Err(ChemistryError::InvalidInput(
                "température et pression strictement positives",
            ));
        }
        let volume = self.moles() * GAS_CONSTANT * t / p;
        let start = match held {
            Held::Pressure => self.enthalpy(t),
            Held::Volume => self.internal_energy(t),
        };
        let state = |hot: f64| -> Result<(f64, Self), ChemistryError> {
            let mut pressure = p;
            let mut burned = self.equilibrium(hot, pressure)?;
            if held == Held::Volume {
                // La pression dépend des moles formées, qui en dépendent peu.
                for _ in 0..60 {
                    let next = burned.moles() * GAS_CONSTANT * hot / volume;
                    let done = (next / pressure - 1.0).abs() < 1e-12;
                    pressure = next;
                    burned = self.equilibrium(hot, pressure)?;
                    if done {
                        break;
                    }
                }
            }
            Ok((pressure, burned))
        };
        let excess = |hot: f64| -> Result<f64, ChemistryError> {
            let (_, burned) = state(hot)?;
            Ok(match held {
                Held::Pressure => burned.enthalpy(hot),
                Held::Volume => burned.internal_energy(hot),
            } - start)
        };
        let (mut cold, mut hot) = (300.0, 3500.0);
        if excess(cold)? > 0.0 || excess(hot)? < 0.0 {
            return Err(ChemistryError::NotFound);
        }
        while hot - cold > 1e-7 {
            let middle = 0.5 * (cold + hot);
            if excess(middle)? > 0.0 {
                hot = middle;
            } else {
                cold = middle;
            }
        }
        let end = 0.5 * (cold + hot);
        let (pressure, burned) = state(end)?;
        Ok((end, pressure, burned))
    }
}
