//! Tokamak à zéro dimension : une température et une densité moyennes.
//!
//! `dW/dt = P_charges + P_ohm + P_ext − P_freinage − W/τ_E`, avec `W = 3 n k T V`.
//! Temps de confinement : loi d'échelle IPB98(y,2) (*ITER Physics Basis*, 1999) ;
//! limites de Greenwald (densité) et de Troyon (pression), qui font disjoncter.
//! Lois **rappelées de mémoire**, non relues. Ni profils, ni cendres d'hélium, ni
//! combustible consommé, ni rayonnement synchrotron.

use crate::CHARGE;
use crate::fusion::Reaction;
use crate::parameters::{bremsstrahlung, spitzer_resistivity};

/// Perméabilité du vide, H/m.
const VACUUM_PERMEABILITY: f64 = 1.256_637_06e-6;

/// Combustible et machine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tokamak {
    /// Grand rayon, m.
    pub major: f64,
    /// Petit rayon, m.
    pub minor: f64,
    /// Allongement de la section.
    pub elongation: f64,
    /// Champ toroïdal, T.
    pub field: f64,
    /// Courant du plasma, A.
    pub current: f64,
    /// Électrons (et ions) par m³.
    pub density: f64,
    /// Chauffage extérieur, W.
    pub heating: f64,
    /// Réaction voulue : D-T, D-D (les deux voies) ou D-³He.
    pub fuel: Reaction,
}

/// Pourquoi le plasma s'est éteint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Disruption {
    /// Densité au-delà de la limite de Greenwald.
    Density,
    /// Pression au-delà de la limite de Troyon.
    Pressure,
}

/// État du plasma.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TokamakState {
    /// Température, keV.
    pub temperature: f64,
    /// Puissance de fusion, W.
    pub fusion: f64,
    /// Part portée par les neutrons, W.
    pub neutrons: f64,
    /// Rayonnement de freinage, W.
    pub radiation: f64,
    /// Temps de confinement, s.
    pub confinement: f64,
    /// Disjonction, s'il y en a eu une.
    pub disruption: Option<Disruption>,
}

impl Tokamak {
    /// Proche d'ITER.
    pub const ITER: Self = Self {
        major: 6.2,
        minor: 2.0,
        elongation: 1.7,
        field: 5.3,
        current: 15e6,
        density: 1.0e20,
        heating: 50e6,
        fuel: Reaction::DeuteriumTritium,
    };

    /// Volume du plasma, m³.
    pub fn volume(&self) -> f64 {
        2.0 * std::f64::consts::PI.powi(2) * self.major * self.minor * self.minor * self.elongation
    }

    /// Densité maximale de Greenwald, m⁻³ : `I / (π a²)` en `10²⁰` pour des MA.
    pub fn greenwald_density(&self) -> f64 {
        self.current * 1e-6 / (std::f64::consts::PI * self.minor * self.minor) * 1e20
    }

    /// Temps de confinement IPB98(y,2), s, pour `loss` W perdus par transport.
    pub fn confinement(&self, loss: f64) -> f64 {
        let mass = match self.fuel {
            Reaction::DeuteriumTritium => 2.5,
            Reaction::DeuteriumHelium => 2.5,
            _ => 2.0,
        };
        0.0562
            * (self.current * 1e-6).powf(0.93)
            * self.field.powf(0.15)
            * (self.density * 1e-19).powf(0.41)
            * (loss * 1e-6).max(1.0).powf(-0.69)
            * self.major.powf(1.97)
            * (self.minor / self.major).powf(0.58)
            * self.elongation.powf(0.78)
            * f64::powf(mass, 0.19)
    }

    /// Puissance de fusion (totale, des neutrons) à `temperature` keV, W.
    pub fn fusion_power(&self, temperature: f64) -> (f64, f64) {
        let n = self.density;
        // Ions d'un mélange à parts égales ; les électrons les neutralisent.
        let channels: &[(Reaction, f64)] = match self.fuel {
            Reaction::DeuteriumTritium => &[(Reaction::DeuteriumTritium, 0.25)],
            // D-³He à 2 pour 1 : `n_D = n_He = n/3`.
            Reaction::DeuteriumHelium => &[(Reaction::DeuteriumHelium, 1.0 / 9.0)],
            // Des ions identiques : chaque paire comptée une fois.
            _ => &[
                (Reaction::DeuteriumNeutron, 0.5),
                (Reaction::DeuteriumProton, 0.5),
            ],
        };
        let mut total = 0.0;
        let mut neutrons = 0.0;
        for &(reaction, pairs) in channels {
            let power = pairs
                * n
                * n
                * reaction.reactivity(temperature)
                * reaction.energy()
                * 1e6
                * CHARGE
                * self.volume();
            total += power;
            neutrons += power * reaction.neutron_share();
        }
        (total, neutrons)
    }

    fn radiation(&self, temperature: f64) -> f64 {
        // `Σ Z² n_Z` : 1 pour l'hydrogène, 5/3 pour D + ³He à parts égales d'ions.
        let z2 = match self.fuel {
            Reaction::DeuteriumHelium => 5.0 / 3.0,
            _ => 1.0,
        };
        bremsstrahlung(self.density, temperature * 1e3, z2 * self.density) * self.volume()
    }

    /// Énergie thermique à `temperature` keV, J.
    pub fn energy(&self, temperature: f64) -> f64 {
        3.0 * self.density * temperature * 1e3 * CHARGE * self.volume()
    }

    /// Fait avancer le plasma de `time` s depuis `temperature` keV.
    pub fn advance(&self, temperature: f64, time: f64) -> TokamakState {
        let mut t = temperature.max(0.01);
        let steps = (time / 0.01).ceil().clamp(1.0, 100_000.0) as u32;
        let h = time / f64::from(steps);
        let mut confinement = 0.0;
        let mut disruption = None;
        for _ in 0..steps {
            let (fusion, neutrons) = self.fusion_power(t);
            // Effet Joule : le courant dans la résistance de Spitzer (neutre
            // parallèle, moitié de celle en travers).
            let area = std::f64::consts::PI * self.minor * self.minor * self.elongation;
            let resistivity = 0.51 * spitzer_resistivity(self.density, t * 1e3, 1.0);
            let ohmic = resistivity * (self.current / area).powi(2) * self.volume();
            let brem = self.radiation(t);
            let heating = fusion - neutrons + ohmic + self.heating;
            let loss = (heating - brem).max(1e6);
            confinement = self.confinement(loss);
            let energy = self.energy(t);
            let next = (energy + h * (heating - brem)) / (1.0 + h / confinement);
            t = (t * next / energy).clamp(0.01, 200.0);
            // `β_N = β[%] a B / I[MA]`, au plus 2,8.
            let pressure = 2.0 * self.density * t * 1e3 * CHARGE;
            let beta = pressure * 2.0 * VACUUM_PERMEABILITY / (self.field * self.field);
            let normal = 100.0 * beta * self.minor * self.field / (self.current * 1e-6);
            if self.density > self.greenwald_density() {
                disruption = Some(Disruption::Density);
            } else if normal > 2.8 {
                disruption = Some(Disruption::Pressure);
            }
            if disruption.is_some() {
                t = 0.01;
                break;
            }
        }
        let (fusion, neutrons) = self.fusion_power(t);
        TokamakState {
            temperature: t,
            fusion,
            neutrons,
            radiation: self.radiation(t),
            confinement,
            disruption,
        }
    }
}
