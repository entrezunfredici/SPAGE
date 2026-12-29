//! Batterie au plomb de 12 V, vue de ses bornes.

use crate::ElectricError;

/// Une batterie de voiture ordinaire : 25 cm entre les bornes, 340 cm² de section, 5 mΩ et
/// 70 A·h. Une autre taille garde les mêmes matières.
const LENGTH: f64 = 0.25;
const SECTION: f64 = 0.034;
const INTERNAL: f64 = 5e-3;
const CAPACITY: f64 = 70.0 * 3600.0;
/// Densité de l'acide, vide et pleine, et tension d'un élément au-dessus de cette densité.
const ACID: [f64; 2] = [1.12, 1.28];
const OVER_ACID: f64 = 0.84;
const CELLS: f64 = 6.0;
/// Chaleur massique (J/(kg·K)) d'une batterie ouverte (SAE 2017-01-1211).
const HEAT: f64 = 1080.0;
/// Échange avec l'air calme, rayonnement compris, en W/(m²·K) : ordre de grandeur.
const TO_AIR: f64 = 10.0;
/// Ébullition de l'acide à 37 % (113 à 116 °C), en K : au-delà elle est détruite.
const BOILING: f64 = 387.0;

/// Une batterie, sa charge et sa température.
#[derive(Debug, Clone, PartialEq)]
pub struct Battery {
    resistance: f64,
    capacity: f64,
    charge: f64,
    /// Capacité thermique, en J/K, et surface, en m².
    stored: f64,
    surface: f64,
    temperature: f64,
    dead: bool,
}

impl Battery {
    /// Batterie pleine, de longueur `length` (m) entre ses bornes, de section `area` (m²), de
    /// masse `mass` (kg), à `temperature` (K).
    pub fn new(length: f64, area: f64, mass: f64, temperature: f64) -> Result<Self, ElectricError> {
        let values = [length, area, mass, temperature];
        if values.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
            return Err(ElectricError::InvalidInput(
                "batterie de grandeurs strictement positives",
            ));
        }
        let capacity = CAPACITY * length * area / (LENGTH * SECTION);
        Ok(Self {
            resistance: INTERNAL * (length / LENGTH) * (SECTION / area),
            capacity,
            charge: capacity,
            stored: HEAT * mass,
            surface: 2.0 * area + 4.0 * length * area.sqrt(),
            temperature,
            dead: false,
        })
    }

    /// Tension à vide, en V : `6 (d + 0,84)`, `d` étant la densité de l'acide, qui baisse avec
    /// la charge. De 12,7 V à 11,8 V, puis nulle une fois vide.
    pub fn emf(&self) -> f64 {
        if self.charge > 0.0 && !self.dead {
            CELLS * (OVER_ACID + ACID[0] + (ACID[1] - ACID[0]) * self.level())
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

    /// Température, en K.
    pub fn temperature(&self) -> f64 {
        self.temperature
    }

    /// Vrai si l'acide a bouilli : plus aucun courant ne passe.
    pub fn dead(&self) -> bool {
        self.dead
    }

    /// Débite `current` (A) pendant `duration` (s) dans un air à `around` (K) ; négatif, il la
    /// recharge.
    pub fn advance(&mut self, current: f64, duration: f64, around: f64) {
        self.charge = (self.charge - current * duration).clamp(0.0, self.capacity);
        let lost = TO_AIR * self.surface * (self.temperature - around);
        self.temperature += (self.resistance * current * current - lost) * duration / self.stored;
        self.dead |= self.temperature >= BOILING;
    }
}
