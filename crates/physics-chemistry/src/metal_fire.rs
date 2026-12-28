//! Métal qui brûle dans l'air : pourquoi presque aucun bloc ne le fait, pourquoi les poudres le
//! font, et ce que l'eau y change.

use crate::{Change, Compound};

/// Dioxygène (mol/(m²·s)) que l'air apporte à une surface en feu : tiré des feux de sodium
/// mesurés, 27 kg/(m²·h) en moyenne, brûlé en Na₂O₂. Étendu aux autres métaux.
const OXYGEN: f64 = 0.163;
/// Part de la chaleur que garde le métal, le reste partant avec la fumée : choix.
const KEPT: f64 = 0.5;
/// Constante de Stefan-Boltzmann (W/(m²·K⁴)), émissivité, échange avec l'air (W/(m²·K)) et
/// température ambiante (K).
const STEFAN: f64 = 5.670_374e-8;
const EMISSIVITY: f64 = 0.9;
const TO_AIR: f64 = 15.0;
const ROOM: f64 = 293.15;
/// Part du dioxygène dans l'air.
const AIR: f64 = 0.21;
/// Chaleur (J/kg) pour chauffer l'eau de 20 à 100 °C et la faire bouillir.
const STEAMING: f64 = 2.59e6;
/// Conductivité de l'air chaud autour d'un grain, en W/(m·K), vers 1 000 K : ordre de grandeur.
const HOT_AIR: f64 = 0.07;
/// Masse volumique de l'aluminium, en kg/m³.
const ALUMINIUM: f64 = 2700.0;

/// Ce qu'une arrosée change à un bloc en feu.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sprayed {
    /// Métal brûlé en plus, en kg/(m²·s).
    pub burned: f64,
    /// Chaleur que le métal reçoit en plus de cette réaction, en W/m².
    pub kept: f64,
    /// Chaleur que l'eau lui prend en bouillant, en W/m².
    pub cooled: f64,
    /// Dihydrogène dégagé, en mol/(m²·s). Il brûle aussitôt au-dessus.
    pub hydrogen: f64,
}

/// Un métal en bloc, chauffé dans l'air.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MetalFire {
    /// Lithium.
    Lithium,
    /// Sodium.
    Sodium,
    /// Magnésium.
    Magnesium,
    /// Aluminium.
    Aluminium,
    /// Fer et acier.
    Iron,
    /// Cuivre.
    Copper,
    /// Zinc.
    Zinc,
}

impl MetalFire {
    /// Tous.
    pub const ALL: [Self; 7] = [
        Self::Lithium,
        Self::Sodium,
        Self::Magnesium,
        Self::Aluminium,
        Self::Iron,
        Self::Copper,
        Self::Zinc,
    ];

    /// Le corps simple.
    pub fn metal(self) -> Compound {
        match self {
            Self::Lithium => Compound::lithium(),
            Self::Sodium => Compound::sodium(),
            Self::Magnesium => Compound::magnesium(),
            Self::Aluminium => Compound::aluminium(),
            Self::Iron => Compound::iron(),
            Self::Copper => Compound::copper(),
            Self::Zinc => Compound::zinc(),
        }
    }

    /// Température (K) de surface à partir de laquelle il peut brûler. Lithium et sodium :
    /// mesures, très dispersées pour le sodium. Magnésium, fer et cuivre : leur fusion ;
    /// aluminium : celle de son oxyde, qui le protège ; zinc : son ébullition.
    pub fn ignition(self) -> f64 {
        match self {
            Self::Lithium => 453.0,
            Self::Sodium => 500.0,
            Self::Magnesium => 923.0,
            Self::Aluminium => 2327.0,
            Self::Iron => 1811.0,
            Self::Copper => 1358.0,
            Self::Zinc => 1180.0,
        }
    }

    /// Métal brûlé, en kg/(m²·s).
    pub fn rate(self) -> f64 {
        self.moles() * self.metal().molar_mass()
    }

    /// Moles de métal brûlées par m² et par seconde.
    fn moles(self) -> f64 {
        let oxygen = (self.change().terms().iter())
            .find(|(c, _)| *c == Compound::oxygen())
            .map_or(f64::INFINITY, |(_, n)| -n);
        OXYGEN / oxygen
    }

    fn change(self) -> Change {
        Change::burning(self.metal()).expect("son oxyde est connu")
    }

    /// Chaleur dégagée, en W/m².
    pub fn power(self) -> f64 {
        self.moles() * self.change().heat()
    }

    /// Chaleur que garde le métal, en W/m².
    pub fn kept(self) -> f64 {
        KEPT * self.power()
    }

    /// Chaleur perdue par la surface à la température d'inflammation, en W/m².
    pub fn lost(self) -> f64 {
        let t = self.ignition();
        EMISSIVITY * STEFAN * (t.powi(4) - ROOM.powi(4)) + TO_AIR * (t - ROOM)
    }

    /// Vrai si un bloc déjà chaud continue de brûler seul : il reçoit de sa combustion plus
    /// qu'il ne perd. Pour une poudre, voir [`MetalFire::grain_burns`].
    pub fn sustains(self) -> bool {
        self.kept() > self.lost()
    }

    /// Une mole de métal prend son oxygène à la vapeur d'eau.
    pub fn in_steam(self) -> Change {
        let metal = (self.metal(), 1.0);
        let steam = |n: f64| (Compound::steam(), n);
        let gas = |n: f64| (Compound::hydrogen(), n);
        let (water, formed) = match self {
            Self::Lithium => (0.5, (Compound::lithium_oxide(), 0.5)),
            Self::Sodium => {
                let formed = [(Compound::sodium_hydroxide(), 1.0), gas(0.5)];
                return Change::new(&[metal, steam(1.0)], &formed).expect("réaction équilibrée");
            }
            Self::Magnesium => (1.0, (Compound::magnesium_oxide(), 1.0)),
            Self::Aluminium => (1.5, (Compound::aluminium_oxide(), 0.5)),
            Self::Iron => (4.0 / 3.0, (Compound::magnetite(), 1.0 / 3.0)),
            Self::Copper => (1.0, (Compound::copper_oxide(), 1.0)),
            Self::Zinc => (1.0, (Compound::zinc_oxide(), 1.0)),
        };
        Change::new(&[metal, steam(water)], &[formed, gas(water)]).expect("réaction équilibrée")
    }

    /// Effet de `water` kg/(m²·s) d'eau arrivant sur un bloc en feu. Toute l'eau bout sur le
    /// métal et le refroidit ; la vapeur l'oxyde, au plus aussi vite que la laisse arriver
    /// l'échange qui amène l'oxygène de l'air. Peu d'eau attise donc le feu, beaucoup
    /// l'éteint. La vapeur ne chasse pas l'air : hypothèse.
    pub fn sprayed(self, water: f64) -> Sprayed {
        let change = self.in_steam();
        let needed = -(change.terms().iter())
            .find(|(c, _)| *c == Compound::steam())
            .map_or(0.0, |(_, n)| *n);
        let freed = (change.terms().iter())
            .find(|(c, _)| *c == Compound::hydrogen())
            .map_or(0.0, |(_, n)| *n);
        let steam = (water / Compound::steam().molar_mass()).min(OXYGEN / AIR);
        let metal = steam / needed;
        Sprayed {
            burned: metal * self.metal().molar_mass(),
            kept: KEPT * metal * change.heat(),
            cooled: water * STEAMING,
            hydrogen: metal * freed,
        }
    }

    /// Masse volumique, en kg/m³ (manuels).
    fn density(self) -> f64 {
        match self {
            Self::Lithium => 534.0,
            Self::Sodium => 970.0,
            Self::Magnesium => 1738.0,
            Self::Aluminium => ALUMINIUM,
            Self::Iron => 7874.0,
            Self::Copper => 8960.0,
            Self::Zinc => 7140.0,
        }
    }

    /// Durée (s) que met un grain de diamètre `diameter` (m) à brûler dans l'air.
    ///
    /// Aluminium : corrélation de Beckstead donnée par Huang et al. (2009),
    /// `t = 7,35e-6 d^1,8 / (T^0,2 p^0,1 X)`, `d` en µm. Autres métaux : même apport d'oxygène
    /// au grain, donc une durée qui suit l'oxygène qu'il lui faut.
    pub fn grain_time(self, diameter: f64) -> f64 {
        let aluminium = 7.35e-6 * (1e6 * diameter).powf(1.8) / (ROOM.powf(0.2) * AIR);
        let needs = |m: Self| {
            let oxygen = OXYGEN / m.moles();
            m.density() / m.metal().molar_mass() * oxygen
        };
        aluminium * needs(self) / needs(Self::Aluminium)
    }

    /// Vrai si un grain chaud continue de brûler seul dans l'air : son feu lui apporte plus
    /// qu'il ne perd par rayonnement et par l'air qui l'entoure (nombre de Nusselt 2). Le
    /// cuivre est écarté par la mesure : ses poussières ne s'enflamment pas (Cashdollar).
    pub fn grain_burns(self, diameter: f64) -> bool {
        if self == Self::Copper || !(diameter.is_finite() && diameter > 0.0) {
            return false;
        }
        let change = self.change();
        let held = self.density() * diameter / 6.0 / self.metal().molar_mass() * change.heat();
        let t = self.ignition();
        let lost = EMISSIVITY * STEFAN * (t.powi(4) - ROOM.powi(4))
            + 2.0 * HOT_AIR / diameter * (t - ROOM);
        KEPT * held / self.grain_time(diameter) > lost
    }
}
