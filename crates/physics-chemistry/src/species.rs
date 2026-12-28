//! Gaz parfaits, avec les polynômes NASA de leurs propriétés thermodynamiques.

use crate::{GAS_CONSTANT, oxidation};

/// Élément chimique.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Element {
    /// Carbone.
    Carbon,
    /// Hydrogène.
    Hydrogen,
    /// Oxygène.
    Oxygen,
    /// Azote.
    Nitrogen,
    /// Lithium.
    Lithium,
    /// Sodium.
    Sodium,
    /// Magnésium.
    Magnesium,
    /// Aluminium.
    Aluminium,
    /// Chlore.
    Chlorine,
    /// Manganèse.
    Manganese,
    /// Fer.
    Iron,
    /// Cuivre.
    Copper,
    /// Zinc.
    Zinc,
    /// Argent.
    Silver,
    /// Phosphore.
    Phosphorus,
    /// Soufre.
    Sulfur,
    /// Calcium.
    Calcium,
    /// Plomb.
    Lead,
    /// Potassium.
    Potassium,
    /// Baryum.
    Barium,
    /// Nickel.
    Nickel,
    /// Cobalt.
    Cobalt,
    /// Étain.
    Tin,
    /// Cadmium.
    Cadmium,
    /// Chrome.
    Chromium,
    /// Fluor.
    Fluorine,
    /// Brome.
    Bromine,
    /// Iode.
    Iodine,
}

impl Element {
    /// Ceux des gaz, dans l'ordre de leurs tableaux.
    pub(crate) const GASES: [Self; 4] =
        [Self::Carbon, Self::Hydrogen, Self::Oxygen, Self::Nitrogen];

    /// Masse molaire, en kg/mol (masses atomiques abrégées de l'IUPAC).
    pub fn molar_mass(self) -> f64 {
        match self {
            Self::Carbon => 12.011e-3,
            Self::Hydrogen => 1.008e-3,
            Self::Oxygen => 15.999e-3,
            Self::Nitrogen => 14.007e-3,
            Self::Lithium => 6.94e-3,
            Self::Sodium => 22.990e-3,
            Self::Magnesium => 24.305e-3,
            Self::Aluminium => 26.982e-3,
            Self::Chlorine => 35.45e-3,
            Self::Manganese => 54.938e-3,
            Self::Iron => 55.845e-3,
            Self::Copper => 63.546e-3,
            Self::Zinc => 65.38e-3,
            Self::Silver => 107.87e-3,
            Self::Phosphorus => 30.974e-3,
            Self::Sulfur => 32.06e-3,
            Self::Calcium => 40.078e-3,
            Self::Lead => 207.2e-3,
            Self::Potassium => 39.098e-3,
            Self::Barium => 137.33e-3,
            Self::Nickel => 58.693e-3,
            Self::Cobalt => 58.933e-3,
            Self::Tin => 118.71e-3,
            Self::Cadmium => 112.41e-3,
            Self::Chromium => 51.996e-3,
            Self::Fluorine => 18.998e-3,
            Self::Bromine => 79.904e-3,
            Self::Iodine => 126.90e-3,
        }
    }
}

/// Espèce gazeuse. Hors du domaine de ses données, sa capacité calorifique garde la valeur
/// du bord.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Species {
    name: &'static str,
    /// Nombre d'atomes, dans l'ordre d'[`Element::GASES`].
    atoms: [u32; 4],
    /// Températures basse, de raccord et haute (K).
    range: [f64; 3],
    low: [f64; 7],
    high: [f64; 7],
}

/// Coefficients de McBride, Gordon et Reno (1993) pour l'isooctane, de GRI-Mech 3.0 pour les
/// autres, sauf le dodécane (mécanisme de Wang, Ra, Jia et Reitz).
impl Species {
    /// Méthane.
    pub const fn methane() -> Self {
        Self {
            name: "CH4",
            atoms: [1, 4, 0, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                5.14987613,
                -0.0136709788,
                4.91800599e-05,
                -4.84743026e-08,
                1.66693956e-11,
                -10246.6476,
                -4.64130376,
            ],
            high: [
                0.074851495,
                0.0133909467,
                -5.73285809e-06,
                1.22292535e-09,
                -1.0181523e-13,
                -9468.34459,
                18.437318,
            ],
        }
    }

    /// Propane.
    pub const fn propane() -> Self {
        Self {
            name: "C3H8",
            atoms: [3, 8, 0, 0],
            range: [300.0, 1000.0, 5000.0],
            low: [
                0.93355381,
                0.026424579,
                6.1059727e-06,
                -2.1977499e-08,
                9.5149253e-12,
                -13958.52,
                19.201691,
            ],
            high: [
                7.5341368,
                0.018872239,
                -6.2718491e-06,
                9.1475649e-10,
                -4.7838069e-14,
                -16467.516,
                -17.892349,
            ],
        }
    }

    /// Isooctane, pour l'essence.
    pub const fn isooctane() -> Self {
        Self {
            name: "C8H18",
            atoms: [8, 18, 0, 0],
            range: [200.0, 1000.0, 6000.0],
            low: [
                0.815737338,
                0.0732643959,
                1.78300688e-05,
                -6.9358962e-08,
                3.21629382e-11,
                -30477.2862,
                24.1509994,
            ],
            high: [
                15.9899273,
                0.055318479,
                -1.95267072e-05,
                3.11779172e-09,
                -1.85312577e-13,
                -35875.7973,
                -60.1161414,
            ],
        }
    }

    /// Dodécane, pour le kérosène et le pétrole.
    pub const fn dodecane() -> Self {
        Self {
            name: "C12H26",
            atoms: [12, 26, 0, 0],
            range: [300.0, 1391.0, 5000.0],
            low: [
                -2.62181594,
                0.147237711,
                -9.43970271e-05,
                3.07441268e-08,
                -4.0360223e-12,
                -40065.4253,
                50.0994626,
            ],
            high: [
                38.5095037,
                0.0563550048,
                -1.914932e-05,
                2.96024862e-09,
                -1.7124415e-13,
                -54884.3465,
                -172.670922,
            ],
        }
    }

    /// Dihydrogène.
    pub const fn hydrogen() -> Self {
        Self {
            name: "H2",
            atoms: [0, 2, 0, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                2.34433112,
                0.00798052075,
                -1.9478151e-05,
                2.01572094e-08,
                -7.37611761e-12,
                -917.935173,
                0.683010238,
            ],
            high: [
                3.3372792,
                -4.94024731e-05,
                4.99456778e-07,
                -1.79566394e-10,
                2.00255376e-14,
                -950.158922,
                -3.20502331,
            ],
        }
    }

    /// Dioxygène.
    pub const fn oxygen() -> Self {
        Self {
            name: "O2",
            atoms: [0, 0, 2, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                3.78245636,
                -0.00299673416,
                9.84730201e-06,
                -9.68129509e-09,
                3.24372837e-12,
                -1063.94356,
                3.65767573,
            ],
            high: [
                3.28253784,
                0.00148308754,
                -7.57966669e-07,
                2.09470555e-10,
                -2.16717794e-14,
                -1088.45772,
                5.45323129,
            ],
        }
    }

    /// Diazote.
    pub const fn nitrogen() -> Self {
        Self {
            name: "N2",
            atoms: [0, 0, 0, 2],
            range: [300.0, 1000.0, 5000.0],
            low: [
                3.298677,
                0.0014082404,
                -3.963222e-06,
                5.641515e-09,
                -2.444854e-12,
                -1020.8999,
                3.950372,
            ],
            high: [
                2.92664,
                0.0014879768,
                -5.68476e-07,
                1.0097038e-10,
                -6.753351e-15,
                -922.7977,
                5.980528,
            ],
        }
    }

    /// Dioxyde de carbone.
    pub const fn carbon_dioxide() -> Self {
        Self {
            name: "CO2",
            atoms: [1, 0, 2, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                2.35677352,
                0.00898459677,
                -7.12356269e-06,
                2.45919022e-09,
                -1.43699548e-13,
                -48371.9697,
                9.90105222,
            ],
            high: [
                3.85746029,
                0.00441437026,
                -2.21481404e-06,
                5.23490188e-10,
                -4.72084164e-14,
                -48759.166,
                2.27163806,
            ],
        }
    }

    /// Monoxyde de carbone.
    pub const fn carbon_monoxide() -> Self {
        Self {
            name: "CO",
            atoms: [1, 0, 1, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                3.57953347,
                -0.00061035368,
                1.01681433e-06,
                9.07005884e-10,
                -9.04424499e-13,
                -14344.086,
                3.50840928,
            ],
            high: [
                2.71518561,
                0.00206252743,
                -9.98825771e-07,
                2.30053008e-10,
                -2.03647716e-14,
                -14151.8724,
                7.81868772,
            ],
        }
    }

    /// Vapeur d'eau.
    pub const fn water() -> Self {
        Self {
            name: "H2O",
            atoms: [0, 2, 1, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                4.19864056,
                -0.0020364341,
                6.52040211e-06,
                -5.48797062e-09,
                1.77197817e-12,
                -30293.7267,
                -0.849032208,
            ],
            high: [
                3.03399249,
                0.00217691804,
                -1.64072518e-07,
                -9.7041987e-11,
                1.68200992e-14,
                -30004.2971,
                4.9667701,
            ],
        }
    }

    /// Radical hydroxyle.
    pub const fn hydroxyl() -> Self {
        Self {
            name: "OH",
            atoms: [0, 1, 1, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                3.99201543,
                -0.00240131752,
                4.61793841e-06,
                -3.88113333e-09,
                1.3641147e-12,
                3615.08056,
                -0.103925458,
            ],
            high: [
                3.09288767,
                0.000548429716,
                1.26505228e-07,
                -8.79461556e-11,
                1.17412376e-14,
                3858.657,
                4.4766961,
            ],
        }
    }

    /// Hydrogène atomique.
    pub const fn atomic_hydrogen() -> Self {
        Self {
            name: "H",
            atoms: [0, 1, 0, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                2.5,
                7.05332819e-13,
                -1.99591964e-15,
                2.30081632e-18,
                -9.27732332e-22,
                25473.6599,
                -0.446682853,
            ],
            high: [
                2.50000001,
                -2.30842973e-11,
                1.61561948e-14,
                -4.73515235e-18,
                4.98197357e-22,
                25473.6599,
                -0.446682914,
            ],
        }
    }

    /// Oxygène atomique.
    pub const fn atomic_oxygen() -> Self {
        Self {
            name: "O",
            atoms: [0, 0, 1, 0],
            range: [200.0, 1000.0, 3500.0],
            low: [
                3.1682671,
                -0.00327931884,
                6.64306396e-06,
                -6.12806624e-09,
                2.11265971e-12,
                29122.2592,
                2.05193346,
            ],
            high: [
                2.56942078,
                -8.59741137e-05,
                4.19484589e-08,
                -1.00177799e-11,
                1.22833691e-15,
                29217.5791,
                4.78433864,
            ],
        }
    }

    /// Monoxyde d'azote.
    pub const fn nitric_oxide() -> Self {
        Self {
            name: "NO",
            atoms: [0, 0, 1, 1],
            range: [200.0, 1000.0, 6000.0],
            low: [
                4.2184763,
                -0.004638976,
                1.1041022e-05,
                -9.3361354e-09,
                2.803577e-12,
                9844.623,
                2.2808464,
            ],
            high: [
                3.2606056,
                0.0011911043,
                -4.2917048e-07,
                6.9457669e-11,
                -4.0336099e-15,
                9920.9746,
                6.3693027,
            ],
        }
    }

    /// Formule, sans indices.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// Nombre d'atomes de l'élément dans une molécule.
    pub fn atoms(&self, element: Element) -> u32 {
        self.atoms.get(element as usize).copied().unwrap_or(0)
    }

    /// Nombre d'oxydation moyen de l'élément ; voir [`crate::Compound::oxidation_number`].
    pub fn oxidation_number(&self, element: Element) -> Option<f64> {
        let atoms: Vec<_> = Element::GASES.into_iter().zip(self.atoms).collect();
        oxidation::number(&atoms, 0, element)
    }

    /// Masse molaire, en kg/mol.
    pub fn molar_mass(&self) -> f64 {
        (Element::GASES.iter().zip(self.atoms))
            .map(|(e, n)| f64::from(n) * e.molar_mass())
            .sum()
    }

    /// Températures (K) entre lesquelles les données sont valables.
    pub fn range(&self) -> [f64; 2] {
        [self.range[0], self.range[2]]
    }

    /// Coefficients à utiliser et température ramenée dans le domaine.
    fn fit(&self, t: f64) -> (&[f64; 7], f64) {
        let inside = t.clamp(self.range[0], self.range[2]);
        let fit = if inside < self.range[1] {
            &self.low
        } else {
            &self.high
        };
        (fit, inside)
    }

    /// Capacité calorifique à pression constante, en J/(mol·K).
    pub fn capacity(&self, t: f64) -> f64 {
        let ([a, b, c, d, e, ..], t) = self.fit(t);
        GAS_CONSTANT * (a + t * (b + t * (c + t * (d + t * e))))
    }

    /// Enthalpie (J/mol), chaleur de formation comprise : elle vaut celle-ci à 298,15 K.
    pub fn enthalpy(&self, t: f64) -> f64 {
        let ([a, b, c, d, e, f, _], inside) = self.fit(t);
        let x = inside;
        let ideal = x * (a + x * (b / 2.0 + x * (c / 3.0 + x * (d / 4.0 + x * e / 5.0)))) + f;
        GAS_CONSTANT * ideal + self.capacity(inside) * (t - inside)
    }

    /// Entropie sous 1 atm, en J/(mol·K).
    pub fn entropy(&self, t: f64) -> f64 {
        let ([a, b, c, d, e, _, g], inside) = self.fit(t);
        let x = inside;
        let ideal = a * x.ln() + x * (b + x * (c / 2.0 + x * (d / 3.0 + x * e / 4.0))) + g;
        GAS_CONSTANT * ideal + self.capacity(inside) * (t / inside).ln()
    }

    /// Enthalpie libre sous 1 atm, en J/mol.
    pub fn gibbs(&self, t: f64) -> f64 {
        self.enthalpy(t) - t * self.entropy(t)
    }
}
