use crate::ThermalError;

/// Fusion à pression constante : énergie d'un kilogramme selon sa température. L'énergie
/// est nulle pour le solide au début de sa fusion. Un corps pur fond à une température ;
/// un mélange, comme une roche, entre deux.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Melting {
    solidus: f64,
    liquidus: f64,
    solid: f64,
    liquid: f64,
    /// Énergie du liquide à la fin de la fusion.
    molten: f64,
}

impl Melting {
    /// Températures de début et de fin de fusion (K), chaleurs massiques du solide et du
    /// liquide (J/(kg·K)), chaleur de fusion (J/kg). Entre les deux températures, la part
    /// de liquide croît en ligne droite.
    pub fn new(
        [solidus, liquidus]: [f64; 2],
        [solid, liquid]: [f64; 2],
        latent: f64,
    ) -> Result<Self, ThermalError> {
        let positive = [solidus, solid, liquid, latent]
            .iter()
            .all(|x| x.is_finite() && *x > 0.0);
        if !(positive && liquidus.is_finite() && liquidus >= solidus) {
            return Err(ThermalError::InvalidInput(
                "fusion : valeurs strictement positives, liquidus au moins égal au solidus",
            ));
        }
        Ok(Self {
            solidus,
            liquidus,
            solid,
            liquid,
            molten: latent + 0.5 * (solid + liquid) * (liquidus - solidus),
        })
    }

    /// Températures (K) de début et de fin de fusion.
    pub fn range(&self) -> [f64; 2] {
        [self.solidus, self.liquidus]
    }

    /// Chaleur massique du solide, en J/(kg·K).
    pub fn solid_capacity(&self) -> f64 {
        self.solid
    }

    /// Énergie (J/kg) du liquide à la fin de la fusion : ce qu'il faut pour fondre
    /// entièrement le solide pris à son début.
    pub fn molten_energy(&self) -> f64 {
        self.molten
    }

    /// Énergie (J/kg) à la température `t` (K) ; celle du solide si un corps pur y fond.
    pub fn energy(&self, t: f64) -> f64 {
        if t <= self.solidus {
            self.solid * (t - self.solidus)
        } else if t < self.liquidus {
            self.molten * (t - self.solidus) / (self.liquidus - self.solidus)
        } else {
            self.molten + self.liquid * (t - self.liquidus)
        }
    }

    /// Température (K) pour l'énergie `energy` (J/kg).
    pub fn temperature(&self, energy: f64) -> f64 {
        if energy <= 0.0 {
            self.solidus + energy / self.solid
        } else if energy < self.molten {
            self.solidus + (self.liquidus - self.solidus) * energy / self.molten
        } else {
            self.liquidus + (energy - self.molten) / self.liquid
        }
    }

    /// Part de liquide, entre 0 et 1.
    pub fn liquid_share(&self, energy: f64) -> f64 {
        (energy / self.molten).clamp(0.0, 1.0)
    }

    /// Énergie `h` telle que `h + pull × T(h) = total`, avec `pull ≥ 0` (J/(kg·K)) : le
    /// cœur d'un pas implicite de conduction.
    pub fn balance(&self, pull: f64, total: f64) -> f64 {
        // `h + pull T(h)` croît : la branche se lit aux deux bouts de la fusion.
        let start = pull * self.solidus;
        let end = self.molten + pull * self.liquidus;
        if total <= start {
            (total - start) / (1.0 + pull / self.solid)
        } else if total < end {
            self.molten * (total - start) / (end - start)
        } else {
            self.molten + (total - end) / (1.0 + pull / self.liquid)
        }
    }
}
