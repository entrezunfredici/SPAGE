//! Batterie au plomb de 12 V, vue de ses bornes.

use crate::ElectricError;

/// Une batterie de voiture ordinaire : 25 cm entre les bornes, 340 cm² de section, 5 mΩ et
/// 70 A·h. Une autre taille garde les mêmes matières.
const LENGTH: f64 = 0.25;
const SECTION: f64 = 0.034;
const INTERNAL: f64 = 5e-3;
const CAPACITY: f64 = 70.0 * 3600.0;
/// Chaleur massique (J/(kg·K)) d'une batterie ouverte (SAE 2017-01-1211).
const HEAT: f64 = 1080.0;
/// Ébullition de l'acide, en K : au-delà elle est détruite.
const BOILING: f64 = 381.0;

/// Une batterie, sa charge et sa température.
#[derive(Debug, Clone, PartialEq)]
pub struct Battery {
    emf: f64,
    resistance: f64,
    capacity: f64,
    charge: f64,
    /// Capacité thermique, en J/K.
    stored: f64,
    temperature: f64,
    dead: bool,
}

impl Battery {
    /// Batterie pleine de tension `emf` (V), de longueur `length` (m) entre ses bornes, de
    /// section `area` (m²), de masse `mass` (kg), à `temperature` (K).
    pub fn new(
        emf: f64,
        length: f64,
        area: f64,
        mass: f64,
        temperature: f64,
    ) -> Result<Self, ElectricError> {
        let values = [emf, length, area, mass, temperature];
        if values.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
            return Err(ElectricError::InvalidInput(
                "batterie de grandeurs strictement positives",
            ));
        }
        let capacity = CAPACITY * length * area / (LENGTH * SECTION);
        Ok(Self {
            emf,
            resistance: INTERNAL * (length / LENGTH) * (SECTION / area),
            capacity,
            charge: capacity,
            stored: HEAT * mass,
            temperature,
            dead: false,
        })
    }

    /// Tension à vide, en V : nulle une fois vide. Elle ne baisse pas avant.
    pub fn emf(&self) -> f64 {
        if self.charge > 0.0 && !self.dead {
            self.emf
        } else {
            0.0
        }
    }

    /// Résistance interne, en Ω.
    pub fn resistance(&self) -> f64 {
        self.resistance
    }

    /// Charge restante, de 0 à 1.
    pub fn level(&self) -> f64 {
        self.charge / self.capacity
    }

    /// Température, en K, sans échange avec l'air.
    pub fn temperature(&self) -> f64 {
        self.temperature
    }

    /// Vrai si l'acide a bouilli : plus aucun courant ne passe.
    pub fn dead(&self) -> bool {
        self.dead
    }

    /// Débite `current` (A) pendant `duration` (s) ; négatif, il la recharge.
    pub fn advance(&mut self, current: f64, duration: f64) {
        self.charge = (self.charge - current * duration).clamp(0.0, self.capacity);
        self.temperature += self.resistance * current * current * duration / self.stored;
        self.dead |= self.temperature >= BOILING;
    }
}
