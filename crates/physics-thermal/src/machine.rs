//! Machines entre deux thermostats, et les deux principes.

use std::{error::Error, fmt};

use crate::{ThermalError, gas::positive};

/// Écart d'énergie ou d'entropie, relatif aux échanges, sous lequel un bilan est juste.
const ROUNDING: f64 = 1e-9;

/// Deux réserves de chaleur, si grandes que leur température ne change pas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thermostats {
    hot: f64,
    cold: f64,
}

impl Thermostats {
    /// Températures en K, la source chaude en premier.
    pub fn new(hot: f64, cold: f64) -> Result<Self, ThermalError> {
        positive(&[hot, cold])?;
        if hot <= cold {
            return Err(ThermalError::InvalidInput(
                "thermostat chaud plus chaud que le froid",
            ));
        }
        Ok(Self { hot, cold })
    }

    /// En K.
    pub fn hot(&self) -> f64 {
        self.hot
    }

    /// En K.
    pub fn cold(&self) -> f64 {
        self.cold
    }

    /// Plus grande part de la chaleur qu'un moteur change en travail (Carnot).
    pub fn best_engine(&self) -> f64 {
        1.0 - self.cold / self.hot
    }

    /// Plus grande chaleur prise au froid par joule de travail.
    pub fn best_refrigerator(&self) -> f64 {
        self.cold / (self.hot - self.cold)
    }

    /// Plus grande chaleur donnée au chaud par joule de travail.
    pub fn best_heat_pump(&self) -> f64 {
        self.hot / (self.hot - self.cold)
    }
}

/// Ce qu'une machine reçoit pendant un tour, en J ; négatif : ce qu'elle donne.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Balance {
    /// Chaleur reçue du thermostat chaud.
    pub hot: f64,
    /// Chaleur reçue du thermostat froid.
    pub cold: f64,
    /// Travail reçu.
    pub work: f64,
}

impl Balance {
    /// Entropie créée par tour, en J/K : `−Q_c/T_c − Q_f/T_f` (Clausius).
    pub fn entropy_created(&self, thermostats: &Thermostats) -> f64 {
        -(self.hot / thermostats.hot + self.cold / thermostats.cold)
    }

    /// Confronte la machine aux deux principes. Donne l'entropie créée par tour (J/K), ou
    /// le principe violé.
    pub fn check(&self, thermostats: &Thermostats) -> Result<f64, Violation> {
        let gained = self.hot + self.cold + self.work;
        let scale = self.hot.abs() + self.cold.abs() + self.work.abs();
        // Écrit pour refuser aussi `NaN`.
        if gained.is_nan() || gained.abs() > ROUNDING * scale {
            return Err(Violation::Energy(gained));
        }
        let created = self.entropy_created(thermostats);
        if created < -ROUNDING * scale / thermostats.cold {
            return Err(Violation::Entropy(created));
        }
        Ok(created)
    }

    /// Rendement d'un moteur : travail donné sur chaleur reçue du chaud. `None` si ce
    /// n'est pas un moteur.
    pub fn engine(&self) -> Option<f64> {
        (self.work < 0.0 && self.hot > 0.0).then(|| -self.work / self.hot)
    }

    /// Efficacité d'un réfrigérateur : chaleur prise au froid sur travail reçu.
    pub fn refrigerator(&self) -> Option<f64> {
        (self.work > 0.0 && self.cold > 0.0).then(|| self.cold / self.work)
    }

    /// Efficacité d'une pompe à chaleur : chaleur donnée au chaud sur travail reçu.
    pub fn heat_pump(&self) -> Option<f64> {
        (self.work > 0.0 && self.hot < 0.0).then(|| -self.hot / self.work)
    }
}

/// Pourquoi une machine est impossible.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Violation {
    /// Premier principe : énergie apparue par tour, en J (négative : disparue).
    Energy(f64),
    /// Second principe : entropie créée par tour, en J/K, négative.
    Entropy(f64),
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Energy(gained) => {
                write!(f, "premier principe violé : {gained} J de trop par tour")
            }
            Self::Entropy(created) => {
                write!(f, "second principe violé : {created} J/K créés par tour")
            }
        }
    }
}

impl Error for Violation {}
