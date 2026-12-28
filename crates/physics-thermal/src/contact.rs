//! Corps mis en contact dans une boîte isolée, et cycle à vapeur.

use crate::{Balance, Substance, ThermalError, curves::crossing, gas::positive};

/// Écart relatif de température qui encadre un changement d'état.
const NEAR: f64 = 1e-9;

/// Équilibre atteint par des corps en contact.
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    /// Température commune, en K.
    pub temperature: f64,
    /// Énergie de chaque corps, en J/kg, dans l'ordre donné.
    pub energies: Vec<f64>,
    /// Entropie créée, en J/K : la chaleur est allée du chaud au froid.
    pub created: f64,
}

impl Contact {
    /// Met en contact des corps de masse (kg) et d'énergie (J/kg) données, sous la pression
    /// `p` (Pa), sans échange avec le dehors. Ils ne se mélangent pas.
    pub fn new(parts: &[(Substance, f64, f64)], p: f64) -> Result<Self, ThermalError> {
        if parts.is_empty() {
            return Err(ThermalError::InvalidInput("au moins un corps"));
        }
        let mut span = [f64::INFINITY, 0.0_f64];
        let (mut energy, mut before) = (0.0, 0.0);
        for (substance, mass, own) in parts {
            positive(&[*mass])?;
            let t = substance.equilibrium(*own, p)?.temperature;
            span = [span[0].min(t), span[1].max(t)];
            energy += mass * own;
            before += mass * substance.entropy_of(*own, p)?;
        }
        let at = |t: f64| -> Result<Vec<f64>, ThermalError> {
            parts.iter().map(|(s, _, _)| s.energy(t, p)).collect()
        };
        let total = |energies: &[f64]| -> f64 {
            (parts.iter().zip(energies))
                .map(|((_, m, _), e)| m * e)
                .sum()
        };
        let found = crossing(
            |t| at(t).map_or(f64::NAN, |energies| total(&energies)),
            energy,
            span,
        );
        // À la température d'un changement d'état, l'énergie saute : la part transformée
        // est ce qui manque.
        let (low, high) = (at(found * (1.0 - NEAR))?, at(found * (1.0 + NEAR))?);
        let share = (energy - total(&low)) / (total(&high) - total(&low));
        let energies: Vec<f64> = (low.iter().zip(&high))
            .map(|(a, b)| a + share * (b - a))
            .collect();
        let mut after = 0.0;
        for ((substance, mass, _), own) in parts.iter().zip(&energies) {
            after += mass * substance.entropy_of(*own, p)?;
        }
        Ok(Self {
            temperature: found,
            energies,
            created: after - before,
        })
    }
}

/// Cycle de Rankine, celui des centrales à vapeur.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteamCycle {
    /// Énergies échangées par kilogramme de fluide, en J/kg.
    pub balance: Balance,
    /// Part de vapeur à la sortie de la turbine ; le reste est liquide.
    pub dryness: f64,
}

impl SteamCycle {
    /// Le fluide bout sous `high` (Pa), est surchauffé jusqu'à `hottest` (K), se détend sans
    /// échange de chaleur jusqu'à `low` (Pa), puis se condense entièrement. Le travail de la
    /// pompe est négligé.
    pub fn new(fluid: Substance, high: f64, low: f64, hottest: f64) -> Result<Self, ThermalError> {
        let boiling = |p| (fluid.boiling_temperature(p)?).ok_or(ThermalError::OutOfRange);
        if high <= low || hottest <= boiling(high)? {
            return Err(ThermalError::InvalidInput(
                "chaudière à plus haute pression que le condenseur, et vapeur sèche",
            ));
        }
        // Eau tout juste condensée : énergie au début de l'ébullition.
        let water = fluid.energy(boiling(low)? * (1.0 - NEAR), low)?;
        let steam = fluid.energy(hottest, high)?;
        let entropy = fluid.entropy(hottest, high)?;
        let exhaust = fluid.energy_at_entropy(entropy, low)?;
        Ok(Self {
            balance: Balance {
                hot: steam - water,
                cold: water - exhaust,
                work: exhaust - steam,
            },
            dryness: fluid.equilibrium(exhaust, low)?.gas,
        })
    }
}
