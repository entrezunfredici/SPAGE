//! Élasticité et pertes internes des matériaux, pour leurs vibrations.
//! Sources et réserves : `.agents/knowledge/physics/waves/impact-sound.md`.

use crate::{Family, Material};

/// Élasticité d'une matière, supposée la même dans toutes les directions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Elasticity {
    /// Module de Young, en Pa.
    pub young: f64,
    /// Coefficient de Poisson.
    pub poisson: f64,
    /// Facteur de perte : part de l'énergie de vibration dissipée par radian.
    pub loss: f64,
    /// Vrai si le module ou le coefficient de Poisson n'a pas de source.
    pub estimated: bool,
    /// Vrai si le facteur de perte n'a pas de source.
    pub loss_estimated: bool,
}

impl Material {
    /// Module de Young, coefficient de Poisson et facteur de perte.
    pub fn elasticity(&self) -> Elasticity {
        let (gigapascals, poisson, estimated) = modulus(self.name);
        // Lus : acier, aluminium, cuivre, laiton, plomb. Le reste est estimé.
        let (loss, loss_estimated) = match self.name {
            "ACIER" => (6e-4, false),
            "ALUMINIUM" => (1e-4, false),
            "CUIVRE" => (2e-3, false),
            "LAITON" => (1e-3, false),
            "PLOMB" => (2e-2, false),
            "ACIER INOX" | "ACIER CR-MO" | "FER" => (6e-4, true),
            "ALU 6061" | "ALU 2014" => (1e-4, true),
            "FONTE" => (5e-3, true),
            // Métaux mous.
            "ETAIN" | "INDIUM" | "THALLIUM" | "BISMUTH" | "LITHIUM" | "SODIUM" | "POTASSIUM"
            | "RUBIDIUM" | "CESIUM" | "CESIUM 137" => (2e-2, true),
            "PIN" | "CHENE" => (1e-2, true),
            _ => match self.family {
                Family::Wood | Family::Stone => (1e-2, true),
                Family::Alloy | Family::Metal | Family::Glass => (1e-3, true),
                Family::Mineral => (5e-4, true),
                Family::Plastic => (5e-2, true),
            },
        };
        Elasticity {
            young: gigapascals * 1e9,
            poisson,
            loss,
            estimated,
            loss_estimated,
        }
    }
}

/// Module de Young (GPa), coefficient de Poisson, et vrai si l'un est estimé.
fn modulus(name: &str) -> (f64, f64, bool) {
    let read = |young, poisson| (young, poisson, false);
    let guess = |young, poisson| (young, poisson, true);
    match name {
        // Bois : module lu le long des fibres, appliqué partout.
        "PIN" => guess(9.0, 0.35),
        "CHENE" => guess(11.0, 0.35),
        "GRANITE" => read(52.0, 0.25),
        "MARBRE" => read(15.0, 0.25),
        "CALCAIRE" => guess(40.0, 0.25),
        "GRES" => guess(20.0, 0.2),
        "ARDOISE" => guess(80.0, 0.25),
        "BETON" => read(17.0, 0.15),
        "BRIQUE" => guess(15.0, 0.2),

        "ACIER" => read(200.0, 0.303),
        "ACIER CR-MO" => guess(200.0, 0.303),
        "ACIER INOX" => read(180.0, 0.305),
        "FONTE" => read(130.0, 0.211),
        "LAITON" => read(113.0, 0.331),
        "BRONZE" => read(108.0, 0.34),
        "CUPRONICKEL" => guess(140.0, 0.33),
        "ALU 6061" | "ALU 2014" => guess(70.0, 0.35),
        "ALLIAGE TITANE" => guess(114.0, 0.32),

        "LITHIUM" => guess(4.9, 0.35),
        "BERYLLIUM" => read(287.0, 0.032),
        "SODIUM" => guess(10.0, 0.35),
        "MAGNESIUM" => read(45.0, 0.29),
        "ALUMINIUM" => read(70.0, 0.35),
        "POTASSIUM" => guess(3.5, 0.35),
        "CALCIUM" => read(20.0, 0.31),
        "SCANDIUM" => read(74.4, 0.279),
        "TITANE" => read(116.0, 0.32),
        "VANADIUM" => read(128.0, 0.37),
        "CHROME" => read(279.0, 0.21),
        "MANGANESE" => guess(198.0, 0.25),
        "FER" => read(211.0, 0.29),
        "COBALT" | "COBALT 60" => read(209.0, 0.31),
        "NICKEL" => read(200.0, 0.31),
        "CUIVRE" => read(130.0, 0.34),
        "ZINC" => read(108.0, 0.25),
        "GALLIUM" => guess(10.0, 0.45),
        "RUBIDIUM" => guess(2.4, 0.35),
        "STRONTIUM" | "STRONTIUM 90" => guess(16.0, 0.28),
        "YTTRIUM" => read(63.5, 0.243),
        "ZIRCONIUM" => read(68.0, 0.34),
        "NIOBIUM" => read(105.0, 0.40),
        "MOLYBDENE" => read(329.0, 0.31),
        "TECHNETIUM" => guess(400.0, 0.30),
        "RUTHENIUM" => read(447.0, 0.30),
        // Valeur de la table douteuse (275), sources en désaccord.
        "RHODIUM" => guess(275.0, 0.26),
        "PALLADIUM" => read(121.0, 0.39),
        "ARGENT" => read(83.0, 0.37),
        "CADMIUM" => read(50.0, 0.30),
        "INDIUM" => guess(11.0, 0.45),
        "ETAIN" => read(50.0, 0.36),
        "CESIUM" | "CESIUM 137" => guess(1.7, 0.35),
        "BARYUM" => guess(13.0, 0.28),
        "LANTHANE" => read(36.6, 0.280),
        "CERIUM" => read(33.6, 0.24),
        "PRASEODYME" => read(37.3, 0.281),
        "NEODYME" => read(41.4, 0.281),
        "PROMETHIUM" => guess(46.0, 0.28),
        "SAMARIUM" => read(49.7, 0.274),
        "EUROPIUM" => read(18.2, 0.152),
        "GADOLINIUM" => read(54.8, 0.259),
        "TERBIUM" => read(55.7, 0.261),
        "DYSPROSIUM" => read(61.4, 0.247),
        "HOLMIUM" => read(64.8, 0.231),
        "ERBIUM" => read(69.9, 0.237),
        "THULIUM" => read(74.0, 0.213),
        "YTTERBIUM" => read(23.9, 0.207),
        "LUTECIUM" => read(68.6, 0.261),
        "HAFNIUM" => read(78.0, 0.37),
        "TANTALE" => read(186.0, 0.34),
        "TUNGSTENE" => read(411.0, 0.28),
        "RHENIUM" => read(463.0, 0.30),
        "OSMIUM" => read(543.0, 0.25),
        "IRIDIUM" => read(528.0, 0.26),
        "PLATINE" => read(168.0, 0.38),
        "OR" => read(78.0, 0.44),
        "THALLIUM" => read(8.0, 0.45),
        "PLOMB" => read(16.0, 0.44),
        "BISMUTH" => read(32.0, 0.33),
        "THORIUM" => read(79.0, 0.27),
        "URANIUM" | "URANIUM ENRICHI" => read(208.0, 0.23),
        "PLUTONIUM" => read(96.0, 0.21),
        "POLONIUM" | "RADIUM" => guess(20.0, 0.3),
        "ACTINIUM" | "AMERICIUM" | "CURIUM" | "BERKELIUM" | "CALIFORNIUM" | "EINSTEINIUM" => {
            guess(50.0, 0.28)
        }
        "PROTACTINIUM" | "NEPTUNIUM" => guess(100.0, 0.25),

        // Milieu de l'intervalle lu, 50 à 90.
        "VERRE" | "VERRE TREMPE" => read(70.0, 0.22),
        "BOROSILICATE" => guess(64.0, 0.2),
        "SILICE FONDUE" => guess(73.0, 0.17),
        "OBSIDIENNE" => guess(70.0, 0.2),
        "QUARTZ" | "AMETHYSTE" => guess(95.0, 0.08),
        "RUBIS" | "SAPHIR" => guess(435.0, 0.25),
        "EMERAUDE" => guess(230.0, 0.25),
        "DIAMANT" => guess(1220.0, 0.1),
        "TOPAZE" => guess(280.0, 0.25),
        "GRENAT" => guess(240.0, 0.27),
        "FLUORITE" => guess(110.0, 0.28),
        "CALCITE" => guess(80.0, 0.3),
        "SEL GEMME" => guess(37.0, 0.25),
        "BRONZE HUILE" => guess(60.0, 0.25),
        // Silicium polycristallin, et les cristaux des DEL (ordre de grandeur).
        "SILICIUM P" | "SILICIUM N" | "SILICIUM P+" | "SILICIUM N+" => guess(160.0, 0.22),
        "ALINGAP P" | "ALINGAP N" => guess(100.0, 0.3),
        "INGAN P" | "INGAN N" => guess(290.0, 0.18),
        "PTFE" => guess(0.5, 0.46),
        "BATTERIE" => guess(1.5, 0.4),
        "MICROCONTROLEUR" | "MICROPROCESSEUR" | "MEMOIRE RAM" | "MEMOIRE FLASH" => {
            guess(20.0, 0.25)
        }
        "CONDENSATEUR" => guess(2.0, 0.35),
        "CARBONE" => guess(10.0, 0.2),
        "GRAPHITE" => guess(10.0, 0.2),
        "CARBURE DE BORE" => guess(450.0, 0.17),
        "AIMANT NEODYME" => guess(160.0, 0.24),
        "AIMANT FERRITE" => guess(180.0, 0.28),
        _ => guess(50.0, 0.3),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Family, MATERIALS};

    #[test]
    fn every_material_has_a_possible_elasticity() {
        for material in MATERIALS {
            let e = material.elasticity();
            // Aucun ne tombe dans le cas par défaut, réservé aux ajouts futurs.
            assert_ne!(
                modulus(material.name),
                (50.0, 0.3, true),
                "{}",
                material.name
            );
            // Un plastique est bien plus souple qu'un métal ou qu'une pierre.
            let (softest, slowest) = match material.family {
                Family::Plastic => (1e8, 200.0),
                _ => (1e9, 700.0),
            };
            assert!(e.young > softest && e.young < 2e12, "{}", material.name);
            assert!(e.poisson >= 0.0 && e.poisson < 0.5, "{}", material.name);
            assert!(e.loss > 0.0 && e.loss < 0.1, "{}", material.name);
            // Vitesse des ondes d'une barre : entre le plomb et le diamant, hors plastiques.
            let speed = (e.young / material.density).sqrt();
            assert!(
                (slowest..19e3).contains(&speed),
                "{} {speed}",
                material.name
            );
        }
    }
}
