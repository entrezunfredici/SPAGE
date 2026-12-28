//! Gaz parfait enfermé, et ses transformations.

use crate::{ThermalError, curves::GAS_CONSTANT};

/// État de référence de l'entropie : 0 °C et 1 bar.
const REFERENCE: [f64; 2] = [273.15, 1e5];

/// Gaz parfait dont les chaleurs massiques ne dépendent pas de la température.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IdealGas {
    /// En J/(kg·K).
    constant: f64,
    gamma: f64,
}

impl IdealGas {
    /// `molar_mass` en kg/mol ; `gamma`, le rapport `c_p / c_v`, plus grand que 1.
    pub fn new(molar_mass: f64, gamma: f64) -> Result<Self, ThermalError> {
        if !(molar_mass.is_finite() && molar_mass > 0.0 && gamma.is_finite() && gamma > 1.0) {
            return Err(ThermalError::InvalidInput(
                "masse molaire strictement positive, rapport des chaleurs plus grand que 1",
            ));
        }
        Ok(Self {
            constant: GAS_CONSTANT / molar_mass,
            gamma,
        })
    }

    /// Air sec près de la température ambiante.
    pub fn air() -> Self {
        Self {
            constant: GAS_CONSTANT / 28.965e-3,
            gamma: 1.4,
        }
    }

    /// Constante massique `r`, en J/(kg·K).
    pub fn constant(&self) -> f64 {
        self.constant
    }

    /// Rapport `c_p / c_v`.
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    /// Chaleur massique à volume constant, en J/(kg·K).
    pub fn capacity_at_volume(&self) -> f64 {
        self.constant / (self.gamma - 1.0)
    }

    /// Chaleur massique à pression constante, en J/(kg·K).
    pub fn capacity_at_pressure(&self) -> f64 {
        self.gamma * self.capacity_at_volume()
    }
}

/// Gaz enfermé, à l'équilibre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasState {
    gas: IdealGas,
    mass: f64,
    temperature: f64,
    volume: f64,
}

impl GasState {
    /// `mass` en kg, `temperature` en K, `volume` en m³.
    pub fn new(
        gas: IdealGas,
        mass: f64,
        temperature: f64,
        volume: f64,
    ) -> Result<Self, ThermalError> {
        positive(&[mass, temperature, volume])?;
        Ok(Self {
            gas,
            mass,
            temperature,
            volume,
        })
    }

    /// Gaz qui remplit `volume` (m³) à `temperature` (K) sous `pressure` (Pa).
    pub fn at_pressure(
        gas: IdealGas,
        pressure: f64,
        temperature: f64,
        volume: f64,
    ) -> Result<Self, ThermalError> {
        positive(&[pressure, temperature, volume])?;
        let mass = pressure * volume / (gas.constant * temperature);
        Self::new(gas, mass, temperature, volume)
    }

    /// Le gaz.
    pub fn gas(&self) -> IdealGas {
        self.gas
    }

    /// En kg.
    pub fn mass(&self) -> f64 {
        self.mass
    }

    /// En K.
    pub fn temperature(&self) -> f64 {
        self.temperature
    }

    /// En m³.
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// `p V = m r T`, en Pa.
    pub fn pressure(&self) -> f64 {
        self.mass * self.gas.constant * self.temperature / self.volume
    }

    /// Énergie interne `U`, en J, nulle au zéro absolu.
    pub fn energy(&self) -> f64 {
        self.mass * self.gas.capacity_at_volume() * self.temperature
    }

    /// Enthalpie `H = U + p V`, en J.
    pub fn enthalpy(&self) -> f64 {
        self.mass * self.gas.capacity_at_pressure() * self.temperature
    }

    /// Entropie `S`, en J/K, nulle à 0 °C sous 1 bar.
    pub fn entropy(&self) -> f64 {
        let [t, p] = REFERENCE;
        let gas = self.gas;
        self.mass
            * (gas.capacity_at_pressure() * (self.temperature / t).ln()
                - gas.constant * (self.pressure() / p).ln())
    }

    /// Énergie libre `F = U − T S`, en J : à température constante, sa variation est le
    /// plus petit travail à fournir. Dépend de la référence de l'entropie.
    pub fn free_energy(&self) -> f64 {
        self.energy() - self.temperature * self.entropy()
    }

    /// Enthalpie libre `G = H − T S`, en J. Dépend de la référence de l'entropie.
    pub fn free_enthalpy(&self) -> f64 {
        self.enthalpy() - self.temperature * self.entropy()
    }

    /// Fait suivre au gaz une transformation.
    pub fn follow(&self, transformation: Transformation) -> Result<Change, ThermalError> {
        let reach = |temperature, volume| Self::new(self.gas, self.mass, temperature, volume);
        let polytropic = |exponent: f64, volume: f64| {
            positive(&[volume])?;
            if !exponent.is_finite() {
                return Err(ThermalError::InvalidInput("exposant fini"));
            }
            // `T V^(n−1)` constant. Le travail et la chaleur viennent chacun de leur
            // intégrale : le premier principe reste une vérification.
            let spread = (volume / self.volume).ln();
            let growth = (1.0 - exponent) * spread;
            let mean = if growth == 0.0 {
                1.0
            } else {
                growth.exp_m1() / growth
            };
            let share = self.mass * self.temperature * spread * mean;
            let gas = self.gas;
            Ok(Change {
                start: *self,
                end: reach(self.temperature * growth.exp(), volume)?,
                work: -gas.constant * share,
                heat: gas.capacity_at_volume() * (gas.gamma - exponent) * share,
                path: Some(Path::Polytropic(exponent)),
            })
        };
        match transformation {
            Transformation::Isochoric { temperature } => Ok(Change {
                start: *self,
                end: reach(temperature, self.volume)?,
                work: 0.0,
                heat: self.mass * self.gas.capacity_at_volume() * (temperature - self.temperature),
                path: Some(Path::Isochoric),
            }),
            Transformation::Isobaric { volume } => polytropic(0.0, volume),
            Transformation::Isothermal { volume } => polytropic(1.0, volume),
            Transformation::Adiabatic { volume } => polytropic(self.gas.gamma, volume),
            Transformation::Polytropic { exponent, volume } => polytropic(exponent, volume),
            Transformation::FreeExpansion { volume } => {
                if volume.is_nan() || volume < self.volume {
                    return Err(ThermalError::InvalidInput(
                        "volume plus grand : un gaz ne se resserre pas seul",
                    ));
                }
                Ok(Change {
                    start: *self,
                    end: reach(self.temperature, volume)?,
                    work: 0.0,
                    heat: 0.0,
                    path: None,
                })
            }
            Transformation::Sudden { pressure } => {
                positive(&[pressure])?;
                // `U₂ + p V₂ = U₁ + p V₁`, avec `p` la pression du dehors.
                let kept = self.energy() + pressure * self.volume;
                let temperature = kept / (self.mass * self.gas.capacity_at_pressure());
                let volume = self.mass * self.gas.constant * temperature / pressure;
                Ok(Change {
                    start: *self,
                    end: reach(temperature, volume)?,
                    work: -pressure * (volume - self.volume),
                    heat: 0.0,
                    path: None,
                })
            }
        }
    }
}

/// Ce que l'on fait subir au gaz. Les cinq premières sont lentes, donc réversibles pour
/// le gaz ; les deux dernières ne le sont pas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Transformation {
    /// Volume constant, jusqu'à une température (K).
    Isochoric {
        /// En K.
        temperature: f64,
    },
    /// Pression constante, jusqu'à un volume (m³).
    Isobaric {
        /// En m³.
        volume: f64,
    },
    /// Température constante, jusqu'à un volume (m³).
    Isothermal {
        /// En m³.
        volume: f64,
    },
    /// Sans chaleur échangée, jusqu'à un volume (m³) : `p V^γ` constant. L'entropie ne
    /// change pas.
    Adiabatic {
        /// En m³.
        volume: f64,
    },
    /// `p Vⁿ` constant, jusqu'à un volume (m³).
    Polytropic {
        /// `n`.
        exponent: f64,
        /// En m³.
        volume: f64,
    },
    /// Détente de Joule : le gaz se répand dans le vide, sans travail ni chaleur.
    FreeExpansion {
        /// En m³.
        volume: f64,
    },
    /// Pression du dehors changée d'un coup (Pa), sans chaleur échangée, jusqu'au nouvel
    /// équilibre.
    Sudden {
        /// En Pa.
        pressure: f64,
    },
}

/// Chemin suivi par une transformation lente.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Path {
    /// Volume constant.
    Isochoric,
    /// `p Vⁿ` constant : `n` vaut 0 à pression constante, 1 à température constante, `γ`
    /// sans échange de chaleur.
    Polytropic(f64),
}

/// Bilan d'une transformation. Ce que le gaz reçoit est positif.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Change {
    start: GasState,
    end: GasState,
    work: f64,
    heat: f64,
    path: Option<Path>,
}

impl Change {
    /// État de départ.
    pub fn start(&self) -> GasState {
        self.start
    }

    /// État d'arrivée.
    pub fn end(&self) -> GasState {
        self.end
    }

    /// Travail reçu par le gaz, en J : `−∫ p dV`, avec la pression du dehors.
    pub fn work(&self) -> f64 {
        self.work
    }

    /// Chaleur reçue par le gaz, en J.
    pub fn heat(&self) -> f64 {
        self.heat
    }

    /// Chemin suivi ; `None` si la transformation est brusque : la pression et la
    /// température du gaz n'ont alors pas de valeur unique en route.
    pub fn path(&self) -> Option<Path> {
        self.path
    }

    /// Variation d'énergie interne, en J. Premier principe : c'est le travail plus la
    /// chaleur.
    pub fn energy(&self) -> f64 {
        self.end.energy() - self.start.energy()
    }

    /// Variation d'entropie, en J/K.
    pub fn entropy(&self) -> f64 {
        self.end.entropy() - self.start.entropy()
    }

    /// Entropie créée (J/K) si la chaleur vient d'un thermostat à `thermostat` (K). Second
    /// principe : elle n'est jamais négative ; sinon, l'échange est impossible.
    pub fn entropy_created(&self, thermostat: f64) -> f64 {
        self.entropy() - self.heat / thermostat
    }

    /// État après la part `share` (de 0 à 1) du chemin.
    pub fn state(&self, share: f64) -> Option<GasState> {
        let share = share.clamp(0.0, 1.0);
        let mut state = self.start;
        match self.path? {
            Path::Isochoric => {
                state.temperature += share * (self.end.temperature - self.start.temperature);
            }
            Path::Polytropic(exponent) => {
                let spread = share * (self.end.volume / self.start.volume).ln();
                state.volume *= spread.exp();
                state.temperature *= ((1.0 - exponent) * spread).exp();
            }
        }
        Some(state)
    }

    /// La même transformation à l'envers ; `None` si elle est irréversible.
    pub fn reversed(&self) -> Option<Self> {
        self.path.map(|path| Self {
            start: self.end,
            end: self.start,
            work: -self.work,
            heat: -self.heat,
            path: Some(path),
        })
    }
}

pub(crate) fn positive(values: &[f64]) -> Result<(), ThermalError> {
    if values.iter().all(|x| x.is_finite() && *x > 0.0) {
        Ok(())
    } else {
        Err(ThermalError::InvalidInput(
            "grandeurs finies et strictement positives",
        ))
    }
}
