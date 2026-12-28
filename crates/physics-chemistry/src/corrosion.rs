//! Métal qui rouille à l'air libre : profondeur perdue selon l'atmosphère et la durée.

use crate::{ChemistryError, Compound};

/// Atmosphère, selon les catégories de la norme ISO 9223:2012.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Atmosphere {
    /// C1 : intérieur chauffé et sec.
    Dry,
    /// C2 : campagne, intérieur non chauffé.
    Rural,
    /// C3 : ville, côte peu salée.
    Urban,
    /// C4 : industrie, côte salée.
    Industrial,
    /// C5 : côte très salée, forte pollution.
    Marine,
    /// CX : en mer, tropiques humides et industriels.
    Extreme,
}

impl Atmosphere {
    /// Toutes, de la plus douce à la plus agressive.
    pub const ALL: [Self; 6] = [
        Self::Dry,
        Self::Rural,
        Self::Urban,
        Self::Industrial,
        Self::Marine,
        Self::Extreme,
    ];
}

/// Eau où trempe le métal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bath {
    /// Eau douce ordinaire.
    Fresh,
    /// Mer.
    Sea,
}

/// Métal attaqué.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Corroding {
    /// Acier au carbone ou fer, sans protection.
    Steel,
    /// Zinc, celui de la galvanisation.
    Zinc,
}

impl Corroding {
    /// Plus petite et plus grande profondeur (m) perdues sur chaque face la première année.
    pub fn first_year(self, air: Atmosphere) -> [f64; 2] {
        let steel = [0.0, 1.3, 25.0, 50.0, 80.0, 200.0, 700.0];
        let zinc = [0.0, 0.1, 0.7, 2.1, 4.2, 8.4, 25.0];
        let table = match self {
            Self::Steel => steel,
            Self::Zinc => zinc,
        };
        let rank = air as usize;
        [table[rank], table[rank + 1]].map(|microns| 1e-6 * microns)
    }

    /// Exposant du temps : la couche formée freine la suite (ISO 9224).
    fn exponent(self) -> f64 {
        match self {
            Self::Steel => 0.523,
            Self::Zinc => 0.813,
        }
    }

    /// Profondeur (m) perdue sur chaque face après `years` années, au milieu de la catégorie.
    /// Au-delà de vingt ans, la vitesse ne baisse plus.
    pub fn depth(self, air: Atmosphere, years: f64) -> Result<f64, ChemistryError> {
        if !(years.is_finite() && years >= 0.0) {
            return Err(ChemistryError::InvalidInput("durée positive"));
        }
        let [low, high] = self.first_year(air);
        let b = self.exponent();
        let slowing = years.min(20.0).powf(b);
        let steady = b * 20f64.powf(b - 1.0) * (years - 20.0).max(0.0);
        Ok(0.5 * (low + high) * (slowing + steady))
    }

    /// Profondeur (m) perdue par face après `years` années dans l'eau.
    ///
    /// Acier : EN 1993-5, droites entre 5, 25, 50, 75 et 100 ans, la dernière étant prolongée.
    /// Zinc : loi en puissance passant par les pertes mesurées à 4 et 8 ans dans le lac de
    /// Gatun et dans la mer au Panama (Porter, 1994) ; au-delà, la vitesse ne baisse plus.
    /// D'autres eaux donnent de deux fois moins à dix fois plus.
    pub fn immersed_depth(self, bath: Bath, years: f64) -> Result<f64, ChemistryError> {
        if !(years.is_finite() && years >= 0.0) {
            return Err(ChemistryError::InvalidInput("durée positive"));
        }
        let ages = [0.0, 5.0, 25.0, 50.0, 75.0, 100.0];
        let table = match (self, bath) {
            (Self::Zinc, _) => {
                // Vitesses moyennes sur 4 et sur 8 ans, en µm par an.
                let [four, eight] = match bath {
                    Bath::Fresh => [13.0, 10.0],
                    Bath::Sea => [20.0, 16.0],
                };
                let (first, last): (f64, f64) = (4e-6 * four, 8e-6 * eight);
                let b = (last / first).log2();
                let slope = b * last / 8.0;
                return Ok(last * (years.min(8.0) / 8.0).powf(b) + slope * (years - 8.0).max(0.0));
            }
            (Self::Steel, Bath::Fresh) => [0.0, 0.15, 0.55, 0.90, 1.15, 1.40],
            (Self::Steel, Bath::Sea) => [0.0, 0.25, 0.90, 1.75, 2.60, 3.50],
        };
        let k = ages[1..5].iter().filter(|age| years > **age).count();
        let slope = (table[k + 1] - table[k]) / (ages[k + 1] - ages[k]);
        Ok(1e-3 * (table[k] + slope * (years - ages[k])))
    }

    /// Masse de produit formée par kilogramme de métal perdu : Fe(OH)₃ pour l'acier, ZnO pour
    /// le zinc.
    pub fn product_ratio(self) -> f64 {
        let (metal, product) = match self {
            Self::Steel => (Compound::iron(), Compound::ferric_hydroxide()),
            Self::Zinc => (Compound::zinc(), Compound::zinc_oxide()),
        };
        product.molar_mass() / metal.molar_mass()
    }
}
