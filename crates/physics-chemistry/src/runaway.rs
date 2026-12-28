//! Batterie au lithium trop chauffée : quatre décompositions qui dégagent de la chaleur, et
//! l'emballement quand elle en gagne plus qu'elle n'en perd.

use crate::{ChemistryError, GAS_CONSTANT};

const STEFAN: f64 = 5.670_374e-8;
/// Épaisseur du film au départ, sans dimension. Bugryniec et al. impriment 0,33, mais seule la
/// valeur du modèle d'origine, 0,033, rend les chaleurs et les seuils qu'ils publient.
const FILM: f64 = 0.033;
/// Changement le plus grand d'une réaction pendant un pas.
const SMALL: f64 = 0.01;
/// Et de la température, en K.
const WARMER: f64 = 0.5;

/// Une décomposition : facteur (1/s), énergie d'activation (J/mol), et chaleur par volume de
/// l'intérieur (J/m³).
#[derive(Debug, Clone, Copy)]
struct Step {
    factor: f64,
    barrier: f64,
    heat: f64,
}

impl Step {
    fn rate(&self, t: f64) -> f64 {
        self.factor * (-self.barrier / (GAS_CONSTANT * t)).exp()
    }
}

/// Matériau de la borne positive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cathode {
    /// Phosphate de fer.
    IronPhosphate,
    /// Dioxyde de cobalt.
    CobaltOxide,
}

impl Cathode {
    /// Film protecteur, borne négative, borne positive, électrolyte. Phosphate : Bugryniec
    /// et al. (2020), tableau 9, colonne A. Cobalt : modèle du NREL, guide d'Altair ; ses
    /// masses par volume (610, 1 221 et 407 kg/m³) sont de mémoire (Kim et al., 2007).
    fn steps(self) -> [Step; 4] {
        let step = |factor, barrier, joules: f64, content: f64| Step {
            factor,
            barrier,
            heat: 1e3 * joules * content,
        };
        match self {
            Self::IronPhosphate => [
                step(1.667e15, 1.5007e5, 578.0, 385.12),
                step(2.0e13, 1.4183e5, 3771.0, 385.12),
                step(1.4e8, 1.0197e5, 292.0, 615.26),
                step(3.598e25, 2.877e5, 170.0, 6.58e-3 / INSIDE),
            ],
            Self::CobaltOxide => [
                step(1.667e15, 1.3508e5, 257.0, 610.4),
                step(2.5e13, 1.3508e5, 1714.0, 610.4),
                step(6.667e11, 1.2225e5, 314.0, 1221.0),
                step(5.14e25, 2.74e5, 155.0, 406.9),
            ],
        }
    }
}

/// Volume de l'intérieur d'un élément 18650, en m³ : celui qui rend les chaleurs du tableau 10
/// de Bugryniec et al.
const INSIDE: f64 = 1.288e-5;
/// Élément 18650 : masse (kg), chaleur massique (J/(kg·K)), surface (m²), émissivité.
const MASS: f64 = 39.9e-3;
const CAPACITY: f64 = 1107.0;
const AREA: f64 = 4.18e-3;
const EMISSIVITY: f64 = 0.8;
/// Échange avec l'air du four, en W/(m²·K) : ordre de grandeur.
const TO_AIR: f64 = 10.0;
/// Température (K) où la soupape s'ouvre et laisse partir le gaz.
const VENTING: f64 = 448.15;

/// Un élément 18650 chargé, à température uniforme. Le court-circuit interne n'est pas
/// compté, ni le gaz qui brûle dehors.
#[derive(Debug, Clone)]
pub struct HotCell {
    steps: [Step; 4],
    temperature: f64,
    /// Ce qui reste du film, de la borne négative et de l'électrolyte, et part décomposée de
    /// la borne positive.
    film: f64,
    negative: f64,
    electrolyte: f64,
    positive: f64,
    /// Épaisseur du film, qui freine la borne négative.
    thickness: f64,
    released: f64,
    power: f64,
    hottest: f64,
    vented: bool,
    time: f64,
}

impl HotCell {
    /// Élément neuf et chargé, à `temperature` (K).
    pub fn new(cathode: Cathode, temperature: f64) -> Result<Self, ChemistryError> {
        if !(temperature.is_finite() && temperature > 0.0) {
            return Err(ChemistryError::InvalidInput(
                "température strictement positive",
            ));
        }
        Ok(Self {
            steps: cathode.steps(),
            temperature,
            film: 0.15,
            negative: 0.75,
            electrolyte: 1.0,
            positive: 0.04,
            thickness: FILM,
            released: 0.0,
            power: 0.0,
            hottest: temperature,
            vented: false,
            time: 0.0,
        })
    }

    /// Vitesses des quatre réactions, en 1/s.
    fn rates(&self) -> [f64; 4] {
        let [film, negative, positive, electrolyte] =
            self.steps.map(|step| step.rate(self.temperature));
        [
            film * self.film,
            negative * self.negative * (-self.thickness / FILM).exp(),
            positive * self.positive * (1.0 - self.positive),
            electrolyte * self.electrolyte,
        ]
    }

    /// Avance de `duration` (s) dans un four à `oven` (K), avec `extra` W de chaleur en plus,
    /// celle d'un courant par exemple.
    pub fn advance(&mut self, oven: f64, extra: f64, duration: f64) -> Result<(), ChemistryError> {
        if !(oven.is_finite() && oven > 0.0 && extra.is_finite())
            || !(duration.is_finite() && duration > 0.0)
        {
            return Err(ChemistryError::InvalidInput(
                "four et durée strictement positifs",
            ));
        }
        let mut left = duration;
        while left > 0.0 {
            let rates = self.rates();
            let power: f64 = (rates.iter().zip(&self.steps))
                .map(|(rate, step)| rate * step.heat * INSIDE)
                .sum();
            let t = self.temperature;
            let to_oven =
                AREA * (TO_AIR * (t - oven) + EMISSIVITY * STEFAN * (t.powi(4) - oven.powi(4)));
            let climb = (power + extra - to_oven) / (MASS * CAPACITY);
            let fastest = [
                rates[0] / self.film.max(SMALL),
                rates[1] / self.negative.max(SMALL),
                rates[2] / self.positive.max(SMALL),
                rates[3] / self.electrolyte.max(SMALL),
            ]
            .into_iter()
            .fold(climb.abs() * SMALL / WARMER, f64::max);
            let step = left.min(SMALL / fastest.max(1e-300)).min(5.0);
            // Chaque corps s'épuise au plus.
            let film = (rates[0] * step).min(self.film);
            let negative = (rates[1] * step).min(self.negative);
            let positive = (rates[2] * step).min(1.0 - self.positive);
            let electrolyte = (rates[3] * step).min(self.electrolyte);
            self.film -= film;
            self.negative -= negative;
            self.thickness += negative;
            self.positive += positive;
            self.electrolyte -= electrolyte;
            let heat: f64 = ([film, negative, positive, electrolyte].iter())
                .zip(&self.steps)
                .map(|(gone, reaction)| gone * reaction.heat * INSIDE)
                .sum();
            self.released += heat;
            self.power = heat / step;
            self.temperature += (heat + (extra - to_oven) * step) / (MASS * CAPACITY);
            self.hottest = self.hottest.max(self.temperature);
            self.vented |= self.temperature >= VENTING;
            left -= step;
        }
        self.time += duration;
        Ok(())
    }

    /// Température, en K.
    pub fn temperature(&self) -> f64 {
        self.temperature
    }

    /// Plus haute température atteinte, en K.
    pub fn hottest(&self) -> f64 {
        self.hottest
    }

    /// Chaleur des décompositions depuis le départ, en J.
    pub fn released(&self) -> f64 {
        self.released
    }

    /// Leur puissance, en W.
    pub fn power(&self) -> f64 {
        self.power
    }

    /// Vrai si la soupape s'est ouverte : l'élément est mort et laisse partir un gaz qui
    /// brûle.
    pub fn vented(&self) -> bool {
        self.vented
    }

    /// Temps écoulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }
}
