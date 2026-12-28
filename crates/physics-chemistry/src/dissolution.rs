//! Solide en grains qu'un acide dissout peu à peu. Le reste du mélange suit aussitôt : entre
//! corps dissous, les réactions d'acide et de base sont quasi immédiates.

use crate::{ChemistryError, Compound, Solution};

/// Diffusion dans l'eau à 25 °C, en m²/s : ions H⁺ et acide acétique.
const PROTON: f64 = 9.31e-9;
const ACETIC: f64 = 1.29e-9;
/// Attaque du calcaire à 25 °C (Plummer et al., 1978) : par H⁺ et par le CO₂ dissous, en m/s,
/// et par l'eau, en mol/(m²·s).
const BY_PROTON: f64 = 5.1e-4;
const BY_GAS: f64 = 3.45e-7;
const BY_WATER: f64 = 1.17e-6;

/// Grains identiques et leur bain.
#[derive(Debug, Clone)]
pub struct Dissolving {
    solution: Solution,
    solid: Compound,
    /// Moles au départ et maintenant.
    first: f64,
    left: f64,
    /// Rayon des grains (m) et surface totale (m²) au départ.
    radius: f64,
    area: f64,
    time: f64,
}

impl Dissolving {
    /// `moles` de calcaire ou de zinc en grains de rayon `radius` (m) et de masse volumique
    /// `density` (kg/m³), dans `solution`. Le zinc demande que celle-ci connaisse sa réaction
    /// avec H⁺ : voir [`Solution::with_change`].
    pub fn new(
        solution: Solution,
        solid: Compound,
        moles: f64,
        radius: f64,
        density: f64,
    ) -> Result<Self, ChemistryError> {
        if ![moles, radius, density]
            .iter()
            .all(|x| x.is_finite() && *x > 0.0)
        {
            return Err(ChemistryError::InvalidInput(
                "grains de taille, masse et densité strictement positives",
            ));
        }
        if solid != Compound::calcite() && solid != Compound::zinc() {
            return Err(ChemistryError::InvalidInput("calcaire ou zinc"));
        }
        Ok(Self {
            solution,
            solid,
            first: moles,
            left: moles,
            radius,
            area: 3.0 * moles * solid.molar_mass() / (density * radius),
            time: 0.0,
        })
    }

    /// Verse des composés dans le bain.
    pub fn pour(&mut self, added: &[(Compound, f64)]) -> Result<(), ChemistryError> {
        self.solution.pour(added)
    }

    /// Le bain.
    pub fn solution(&self) -> &Solution {
        &self.solution
    }

    /// Moles de solide qui restent.
    pub fn left(&self) -> f64 {
        self.left + self.solution.amount(self.solid)
    }

    /// Temps écoulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Vitesse, en mol/s. L'acide diffuse vers des grains immobiles (`k = D / r`), et il en
    /// faut deux H⁺ par mole ; pour le calcaire, la réaction de surface freine aussi. Le zinc
    /// est supposé réagir dès que l'acide arrive : c'est un maximum.
    pub fn rate(&self) -> f64 {
        // Le bain est saturé.
        if self.left <= 0.0 || self.solution.amount(self.solid) > 0.0 {
            return 0.0;
        }
        let shrunk = (self.left / self.first).cbrt();
        // De mol/L en mol/m³.
        let held = |c: Compound| 1e3 * self.solution.concentration(c);
        let protons = held(Compound::proton());
        let supply = (PROTON * protons + ACETIC * held(Compound::acetic_acid()))
            / (self.radius * shrunk)
            / 2.0;
        let flux = if self.solid == Compound::calcite() {
            let surface = BY_PROTON * protons;
            surface * supply / (surface + supply)
                + BY_GAS * held(Compound::dissolved_carbon_dioxide())
                + BY_WATER
        } else {
            supply
        };
        self.area * shrunk * shrunk * flux
    }

    /// Avance de `duration` (s), par pas où rien ne change de plus de 2 % du départ.
    pub fn advance(&mut self, duration: f64) -> Result<(), ChemistryError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(ChemistryError::InvalidInput("durée strictement positive"));
        }
        let mut remaining = duration;
        while remaining > 0.0 {
            let rate = self.rate();
            if rate <= 0.0 {
                break;
            }
            // Chaque mole de solide prend deux moles d'acide.
            let acid = self.solution.amount(Compound::proton())
                + self.solution.amount(Compound::acetic_acid());
            let most = self.first * (0.05 * acid / self.first).clamp(1e-4, 0.02);
            let time = remaining.min(most / rate);
            let gone = (rate * time).min(self.left);
            self.solution.pour(&[(self.solid, gone)])?;
            self.left -= gone;
            if self.left < 1e-9 * self.first {
                self.left = 0.0;
            }
            remaining -= time;
        }
        self.time += duration;
        Ok(())
    }
}
