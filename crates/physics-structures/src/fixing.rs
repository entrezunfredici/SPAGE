//! Fixations entre deux pièces et leur résistance.

use crate::{Family, Material};

/// Résistances d'une section de contact, en Pa.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Strength {
    /// Traction.
    pub tension: f64,
    /// Compression.
    pub compression: f64,
    /// Cisaillement.
    pub shear: f64,
}

impl Strength {
    /// Valeurs données en MPa.
    pub const fn megapascals(tension: f64, compression: f64, shear: f64) -> Self {
        Self {
            tension: tension * 1e6,
            compression: compression * 1e6,
            shear: shear * 1e6,
        }
    }

    /// La plus faible des deux, terme à terme.
    pub fn weakest(self, other: Self) -> Self {
        Self {
            tension: self.tension.min(other.tension),
            compression: self.compression.min(other.compression),
            shear: self.shear.min(other.shear),
        }
    }
}

/// Manière de fixer une pièce posée contre une autre.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fixing {
    /// Simplement posé : aucune liaison.
    Resting,
    /// Colle.
    Glue,
    /// Clous ou vis.
    Nails,
    /// Boulons.
    Bolts,
    /// Mortier.
    Mortar,
    /// Scellement au ciment.
    Cement,
    /// Soudure.
    Weld,
    /// Ancrage dans des fondations (au sol seulement).
    Anchor,
    /// La matière elle-même, entre les morceaux convexes d'une pièce creuse ou
    /// percée. Ne se choisit pas à la pose.
    Whole,
}

const ANY: f64 = 1e6;

/// Métaux qu'on sait souder entre eux ; sinon il faut le même matériau.
fn weld_group(material: &Material) -> &'static str {
    match material.name {
        "ACIER" | "ACIER INOX" | "ACIER CR-MO" | "FER" | "FONTE" => "FERREUX",
        "ALUMINIUM" | "ALU 6061" | "ALU 2014" => "ALUMINIUM",
        "CUIVRE" | "LAITON" | "BRONZE" | "CUPRONICKEL" => "CUIVREUX",
        name => name,
    }
}

impl Fixing {
    /// Les fixations qu'on peut choisir, dans l'ordre.
    pub const ALL: [Self; 8] = [
        Self::Resting,
        Self::Glue,
        Self::Nails,
        Self::Bolts,
        Self::Mortar,
        Self::Cement,
        Self::Weld,
        Self::Anchor,
    ];

    /// Nom affiché, sans accents.
    pub fn name(self) -> &'static str {
        match self {
            Self::Resting => "SIMPLEMENT POSE",
            Self::Glue => "COLLE",
            Self::Nails => "CLOUS OU VIS",
            Self::Bolts => "BOULONS",
            Self::Mortar => "MORTIER",
            Self::Cement => "SCELLEMENT AU CIMENT",
            Self::Weld => "SOUDURE",
            Self::Anchor => "ANCRAGE EN FONDATION",
            Self::Whole => "MATIERE",
        }
    }

    /// Possible entre ces deux matériaux ; `None` désigne le sol.
    pub fn joins(self, a: &Material, b: Option<&Material>) -> bool {
        let Some(b) = b else {
            return matches!(self, Self::Resting | Self::Anchor);
        };
        let (x, y) = (a.family, b.family);
        let wood = |f: Family| f == Family::Wood;
        let stone = |f: Family| f == Family::Stone;
        // Ni clou ni boulon : la matière éclaterait.
        let brittle = |f: Family| matches!(f, Family::Stone | Family::Glass | Family::Mineral);
        match self {
            Self::Resting | Self::Glue => true,
            Self::Nails => (wood(x) && !brittle(y)) || (wood(y) && !brittle(x)),
            Self::Bolts => !brittle(x) && !brittle(y),
            Self::Mortar => stone(x) && stone(y),
            Self::Cement => (stone(x) && (stone(y) || y.metallic())) || (stone(y) && x.metallic()),
            Self::Weld => x.metallic() && y.metallic() && weld_group(a) == weld_group(b),
            Self::Anchor => false,
            Self::Whole => a.name == b.name,
        }
    }

    /// Résistance propre de la fixation, avant limitation par les matériaux.
    /// La compression est portée par le contact lui-même, sauf mention.
    fn own(self) -> Strength {
        match self {
            Self::Resting => Strength::megapascals(0.0, ANY, 0.0),
            // Seuil minimal cité pour un adhésif ; les colles courantes sont plus fortes.
            Self::Glue => Strength::megapascals(0.7, ANY, 0.7),
            // Estimation du projet.
            Self::Nails => Strength::megapascals(0.5, ANY, 1.0),
            // Boulons 8.8 (800 MPa) occupant 1 % de la surface ; cisaillement 0,6.
            Self::Bolts => Strength::megapascals(8.0, ANY, 4.8),
            // Pierre naturelle (Eurocode 6, annexe nationale) ; mortier type S.
            Self::Mortar => Strength::megapascals(0.2, 12.4, 0.1),
            // Ciment Portland ; cisaillement estimé.
            Self::Cement => Strength::megapascals(2.8, 14.0, 2.8),
            // Métal d'apport E60 (410 MPa) ; cisaillement 0,6.
            Self::Weld => Strength::megapascals(410.0, ANY, 246.0),
            // Sol : estimation du projet.
            Self::Anchor => Strength::megapascals(0.1, 1.0, 0.1),
            // Limitée par le matériau seul.
            Self::Whole => Strength::megapascals(ANY, ANY, ANY),
        }
    }

    /// Résistance de la liaison : jamais plus forte que les matériaux joints.
    pub fn strength(self, a: &Material, b: Option<&Material>) -> Strength {
        let mut strength = self.own().weakest(a.strength);
        if let Some(b) = b {
            strength = strength.weakest(b.strength);
        }
        strength
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn named(name: &str) -> &'static Material {
        Material::named(name).unwrap()
    }

    #[test]
    fn fixings_follow_the_materials() {
        let (wood, stone, steel, copper) = (
            named("PIN"),
            named("GRANITE"),
            named("ACIER"),
            named("CUIVRE"),
        );
        let possible = |a, b: &'static Material| {
            Fixing::ALL
                .into_iter()
                .filter(|f| f.joins(a, Some(b)))
                .collect::<Vec<_>>()
        };
        use Fixing::{Bolts, Cement, Glue, Mortar, Nails, Resting, Weld};
        assert_eq!(possible(wood, wood), [Resting, Glue, Nails, Bolts]);
        assert_eq!(possible(stone, stone), [Resting, Glue, Mortar, Cement]);
        assert_eq!(possible(steel, steel), [Resting, Glue, Bolts, Weld]);
        assert_eq!(possible(wood, stone), [Resting, Glue]);
        assert_eq!(possible(wood, steel), [Resting, Glue, Nails, Bolts]);
        assert_eq!(possible(stone, steel), [Resting, Glue, Cement]);
        // Verres et minéraux : seulement posés ou collés.
        for fragile in [named("VERRE"), named("RUBIS")] {
            for other in [wood, stone, steel, fragile] {
                assert_eq!(possible(fragile, other), [Resting, Glue]);
                assert_eq!(possible(other, fragile), [Resting, Glue]);
            }
        }
        // Soudure : même groupe seulement.
        assert!(!Weld.joins(steel, Some(copper)));
        assert!(Weld.joins(steel, Some(named("FER"))));
        assert!(Weld.joins(named("OR"), Some(named("OR"))));
        // La liaison n'est jamais plus forte que le plus faible matériau.
        assert_eq!(Weld.strength(named("PLOMB"), None).tension, 12e6);
        assert_eq!(Glue.strength(wood, Some(stone)).tension, 0.7e6);
    }
}
