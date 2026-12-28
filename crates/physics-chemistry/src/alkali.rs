//! Lithium ou sodium posé sur l'eau : `2 M + 2 H₂O → 2 M⁺ + 2 OH⁻ + H₂`.

use crate::{Arrhenius, ChemistryError, Compound, Couple, FARADAY, GAS_CONSTANT, Redox};

/// Eau à 25 °C : kg/m³ et J/(kg·K).
const DENSITY: f64 = 997.0;
const CAPACITY: f64 = 4180.0;
/// Température de référence de la corrosion du lithium, en K.
const REFERENCE: f64 = 298.15;
/// Au-delà, aucune vitesse n'a été mesurée : elle garde sa valeur (K).
const HOTTEST: f64 = 333.15;
/// Eau la plus froide qui a fait exploser le sodium, en K.
const EXPLOSIVE: f64 = 300.15;
const BOILING: f64 = 373.15;
/// Eau la plus froide où 2 g de sodium explosent encore, en K.
const COLDEST: f64 = 288.15;
/// Métal pris dans une explosion, au plus (kg), et part de son énergie dans le souffle.
const LARGEST: f64 = 0.1;
const EFFICIENCY: f64 = 0.08;
/// Vitesse (m/s) d'échange de la vapeur avec une surface dans l'air calme : analogie de Lewis
/// pour 5 W/(m²·K).
const TRANSFER: f64 = 4.5e-3;

/// Métal alcalin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlkaliMetal {
    /// Il reste solide.
    Lithium,
    /// Il fond, et glisse sur un film de gaz.
    Sodium,
}

impl AlkaliMetal {
    /// Le métal et son ion.
    pub fn compounds(self) -> [Compound; 2] {
        match self {
            Self::Lithium => [Compound::lithium(), Compound::lithium_ion()],
            Self::Sodium => [Compound::sodium(), Compound::sodium_ion()],
        }
    }

    /// Masse volumique, en kg/m³ : lithium solide, sodium juste fondu.
    pub fn density(self) -> f64 {
        match self {
            Self::Lithium => 534.0,
            Self::Sodium => 927.0,
        }
    }

    /// Réaction avec l'eau.
    pub fn reaction(self) -> Redox {
        let [metal, ion] = self.compounds();
        (Couple::new(Compound::proton(), Compound::hydrogen()))
            .and_then(|water| Redox::new(&water, &Couple::new(ion, metal)?))
            .expect("couples équilibrés")
            .in_base()
    }

    /// Métal consommé par surface et par seconde, en mol/(m²·s), dans une eau à `t` (K) qui
    /// contient déjà `hydroxide` mol/L.
    ///
    /// Sodium : loi ajustée sur les cinq mesures d'Ashworth de 20 à 60 °C. Lithium : corrosion
    /// mesurée dans 3 à 5 mol/L de LiOH, de 4 à 60 °C, prolongée vers l'eau pure.
    pub fn rate(self, t: f64, hydroxide: f64) -> f64 {
        let t = t.min(HOTTEST);
        match self {
            Self::Sodium => Arrhenius {
                factor: 3.55e6,
                exponent: 0.0,
                energy: 33.26e3,
            }
            .at(t),
            Self::Lithium => {
                let law = Arrhenius {
                    factor: 1.0,
                    exponent: 0.0,
                    energy: 15.5 * 4184.0,
                };
                let current = 310.0 * (54.1 - 10.0 * hydroxide).max(0.0);
                current / FARADAY * law.at(t) / law.at(REFERENCE)
            }
        }
    }

    /// Délai moyen (s) avant l'explosion d'une bille de 1 g posée sur une eau à `t` (K),
    /// d'après la courbe tracée sur 43 essais ; `None` si elle n'explose pas. Les essais sont
    /// très dispersés. Le lithium froid n'explose pas.
    pub fn explosion_delay(self, t: f64) -> Option<f64> {
        let delay = 15.38 * (-0.0425 * (t - 283.15)).exp() - 0.335;
        (self == Self::Sodium && t > EXPLOSIVE).then_some(delay.max(0.0))
    }

    /// Délai (s) avant l'explosion d'un morceau de plus de 1 g plongé dans une eau à `water`
    /// (K), quand sa surface est à `metal` (K).
    ///
    /// Sodium : loi mesurée sur 2 g ; plus rien sous 15 °C, où le délai devient infini.
    /// Lithium : il faut du métal à plus de 400 °C et de l'eau à plus de 30 °C ; l'explosion
    /// est alors immédiate.
    pub fn plunged_explosion_delay(self, metal: f64, water: f64) -> Option<f64> {
        match self {
            Self::Sodium => (water >= COLDEST).then(|| 13.3 * (-(water - 273.15) / 41.6).exp()),
            Self::Lithium => (metal > 673.15 && water > 303.15).then_some(0.0),
        }
    }

    /// Métal (kg) pris dans une seule explosion d'un morceau de `mass` : au-delà de 100 g, les
    /// essais montrent plusieurs explosions, chacune d'une partie du métal.
    pub fn engaged(self, mass: f64) -> f64 {
        mass.min(LARGEST)
    }

    /// Énergie (J) de l'onde de choc quand `mass` (kg) de métal explose. Les rendements
    /// mesurés vont de 0,01 à 8 % de l'énergie chimique ; c'est ici le plus grand.
    pub fn blast_energy(self, mass: f64) -> f64 {
        let [solid, _] = self.compounds();
        let reaction = self.reaction();
        EFFICIENCY * mass / solid.molar_mass() * reaction.heat() / f64::from(reaction.electrons())
    }

    /// Métal consommé par l'air humide, en mol/(m²·s), à `t` (K) et `humidity` d'humidité
    /// relative (de 0 à 1). Chaque molécule d'eau qui atteint la surface réagit : la croûte
    /// d'hydroxyde n'est pas comptée, donc c'est un maximum. L'air ne fait pas exploser.
    pub fn humid_air_rate(self, t: f64, humidity: f64) -> f64 {
        let boiling = Compound::steam().gibbs(t) - Compound::water().gibbs(t);
        let pressure = 1e5 * humidity.clamp(0.0, 1.0) * (-boiling / (GAS_CONSTANT * t)).exp();
        TRANSFER * pressure / (GAS_CONSTANT * t)
    }
}

/// Bille de métal qui se consume dans une eau en excès, bien mélangée et isolée. L'explosion
/// n'est pas calculée : voir [`AlkaliMetal::explosion_delay`].
#[derive(Debug, Clone, PartialEq)]
pub struct MetalInWater {
    metal: AlkaliMetal,
    /// Moles au départ.
    moles: f64,
    /// Rayon au départ et maintenant, en m.
    first: f64,
    radius: f64,
    water: f64,
    start: f64,
    /// Chaleur dégagée par mole de métal, en J.
    energy: f64,
    /// Vitesse imposée, en mol/(m²·s).
    held: Option<f64>,
    time: f64,
}

impl MetalInWater {
    /// `mass` de métal et `water` d'eau en kg, celle-ci à `temperature` (K) entre 0 et 100 °C.
    pub fn new(
        metal: AlkaliMetal,
        mass: f64,
        water: f64,
        temperature: f64,
    ) -> Result<Self, ChemistryError> {
        if !(mass.is_finite() && mass > 0.0 && water.is_finite() && water >= 20.0 * mass) {
            return Err(ChemistryError::InvalidInput(
                "métal dans au moins vingt fois sa masse d'eau",
            ));
        }
        if !(273.15..=BOILING).contains(&temperature) {
            return Err(ChemistryError::InvalidInput("eau liquide"));
        }
        let radius = (3.0 * mass / (4.0 * std::f64::consts::PI * metal.density())).cbrt();
        let [solid, _] = metal.compounds();
        let reaction = metal.reaction();
        Ok(Self {
            metal,
            moles: mass / solid.molar_mass(),
            first: radius,
            radius,
            water,
            start: temperature,
            energy: reaction.heat() / f64::from(reaction.electrons()),
            held: None,
            time: 0.0,
        })
    }

    /// Impose la vitesse, en mol/(m²·s). Une goutte de lithium fondu en perd de 10 à 50,
    /// quelles que soient les températures.
    pub fn with_rate(mut self, rate: f64) -> Result<Self, ChemistryError> {
        if !(rate.is_finite() && rate > 0.0) {
            return Err(ChemistryError::InvalidInput("vitesse strictement positive"));
        }
        self.held = Some(rate);
        Ok(self)
    }

    /// Moles de métal consommées quand le rayon vaut `radius`.
    fn consumed_at(&self, radius: f64) -> f64 {
        self.moles * (1.0 - (radius / self.first).powi(3))
    }

    fn temperature_at(&self, radius: f64) -> f64 {
        let warmed = self.energy * self.consumed_at(radius) / (self.water * CAPACITY);
        (self.start + warmed).min(BOILING)
    }

    fn hydroxide_at(&self, radius: f64) -> f64 {
        self.consumed_at(radius) * DENSITY / self.water / 1e3
    }

    /// Vitesse du recul de la surface, en m/s.
    fn shrinking(&self, radius: f64) -> f64 {
        let radius = radius.max(0.0);
        let [metal, _] = self.metal.compounds();
        let rate = self.held.unwrap_or_else(|| {
            (self.metal).rate(self.temperature_at(radius), self.hydroxide_at(radius))
        });
        rate * metal.molar_mass() / self.metal.density()
    }

    /// Avance de `duration` (s). Ordre 4 ; le rayon perd au plus 2 % de sa valeur de départ
    /// par pas.
    pub fn advance(&mut self, duration: f64) -> Result<(), ChemistryError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(ChemistryError::InvalidInput("durée strictement positive"));
        }
        let mut left = duration;
        while left > 0.0 && self.radius > 0.0 {
            let r = self.radius;
            let a = self.shrinking(r);
            if a <= 0.0 {
                break;
            }
            let time = left.min(0.02 * self.first / a);
            let b = self.shrinking(r - 0.5 * time * a);
            let c = self.shrinking(r - 0.5 * time * b);
            let d = self.shrinking(r - time * c);
            self.radius = (r - time * (a + 2.0 * (b + c) + d) / 6.0).max(0.0);
            left -= time;
        }
        self.time += duration;
        Ok(())
    }

    /// Le métal.
    pub fn metal(&self) -> AlkaliMetal {
        self.metal
    }

    /// Temps écoulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Rayon de la bille, en m ; nul quand tout est consommé.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Métal consommé, en mol.
    pub fn consumed(&self) -> f64 {
        self.consumed_at(self.radius)
    }

    /// Dihydrogène dégagé, en mol.
    pub fn hydrogen(&self) -> f64 {
        0.5 * self.consumed()
    }

    /// Ions hydroxyde dans l'eau, en mol/L.
    pub fn hydroxide(&self) -> f64 {
        self.hydroxide_at(self.radius)
    }

    /// Chaleur dégagée, en J. Celle du dihydrogène qui brûle n'est pas comprise.
    pub fn heat(&self) -> f64 {
        self.energy * self.consumed()
    }

    /// Température de l'eau, en K, qui garde toute la chaleur ; à 100 °C, elle bout.
    pub fn water_temperature(&self) -> f64 {
        self.temperature_at(self.radius)
    }
}
