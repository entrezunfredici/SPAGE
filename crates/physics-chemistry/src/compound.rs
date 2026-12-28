//! Métaux, ions, solides, liquides et gaz qui réagissent dans l'eau ou brûlent.

use crate::{Element, TABLES, oxidation};

/// État d'un composé. Il fixe son activité.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Solide pur : activité 1.
    Solid,
    /// Eau, toujours en excès : activité 1.
    Liquid,
    /// Dissous : activité égale à la concentration en mol/L.
    Dissolved,
    /// Gaz sous 1 bar : activité 1.
    Gas,
}

/// Composé, avec son enthalpie et son enthalpie libre de formation à 25 °C sous 1 bar. Par
/// convention, elles sont nulles pour les corps simples et pour H⁺.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Compound {
    name: &'static str,
    atoms: &'static [(Element, u32)],
    charge: i32,
    phase: Phase,
    /// En J/mol.
    enthalpy: f64,
    /// En J/mol.
    gibbs: f64,
}

/// Valeurs des tables NBS (Wagman et al., 1982), version corrigée du NIST, en kJ/mol.
macro_rules! compounds {
    ($($(#[$doc:meta])* $id:ident: $name:literal, $charge:literal, $phase:ident,
        [$(($element:ident, $n:literal)),+], $enthalpy:literal, $gibbs:literal;)+) => {
        impl Compound {
            /// Tous les composés connus.
            pub const ALL: &'static [Self] = &[$(Self::$id()),+];

            $($(#[$doc])* pub const fn $id() -> Self {
                Self {
                    name: $name,
                    atoms: &[$((Element::$element, $n)),+],
                    charge: $charge,
                    phase: Phase::$phase,
                    enthalpy: 1e3 * $enthalpy,
                    gibbs: 1e3 * $gibbs,
                }
            })+
        }
    };
}

compounds! {
    /// Eau liquide.
    water: "H2O", 0, Liquid, [(Hydrogen, 2), (Oxygen, 1)], -285.830, -237.129;
    /// Ion hydrogène.
    proton: "H+", 1, Dissolved, [(Hydrogen, 1)], 0.0, 0.0;
    /// Ion hydroxyde.
    hydroxide: "OH-", -1, Dissolved, [(Hydrogen, 1), (Oxygen, 1)], -229.994, -157.244;
    /// Dihydrogène.
    hydrogen: "H2", 0, Gas, [(Hydrogen, 2)], 0.0, 0.0;
    /// Dioxygène.
    oxygen: "O2", 0, Gas, [(Oxygen, 2)], 0.0, 0.0;
    /// Eau oxygénée.
    peroxide: "H2O2", 0, Dissolved, [(Hydrogen, 2), (Oxygen, 2)], -191.17, -134.03;
    /// Dichlore.
    chlorine: "Cl2", 0, Gas, [(Chlorine, 2)], 0.0, 0.0;
    /// Ion chlorure.
    chloride: "Cl-", -1, Dissolved, [(Chlorine, 1)], -167.159, -131.228;
    /// Lithium.
    lithium: "Li", 0, Solid, [(Lithium, 1)], 0.0, 0.0;
    /// Ion lithium.
    lithium_ion: "Li+", 1, Dissolved, [(Lithium, 1)], -278.49, -293.31;
    /// Sodium.
    sodium: "Na", 0, Solid, [(Sodium, 1)], 0.0, 0.0;
    /// Ion sodium.
    sodium_ion: "Na+", 1, Dissolved, [(Sodium, 1)], -240.12, -261.905;
    /// Magnésium.
    magnesium: "Mg", 0, Solid, [(Magnesium, 1)], 0.0, 0.0;
    /// Ion magnésium.
    magnesium_ion: "Mg2+", 2, Dissolved, [(Magnesium, 1)], -466.85, -454.8;
    /// Aluminium.
    aluminium: "Al", 0, Solid, [(Aluminium, 1)], 0.0, 0.0;
    /// Ion aluminium.
    aluminium_ion: "Al3+", 3, Dissolved, [(Aluminium, 1)], -531.0, -485.0;
    /// Zinc.
    zinc: "Zn", 0, Solid, [(Zinc, 1)], 0.0, 0.0;
    /// Ion zinc.
    zinc_ion: "Zn2+", 2, Dissolved, [(Zinc, 1)], -153.89, -147.06;
    /// Fer.
    iron: "Fe", 0, Solid, [(Iron, 1)], 0.0, 0.0;
    /// Ion ferreux.
    ferrous_ion: "Fe2+", 2, Dissolved, [(Iron, 1)], -89.1, -78.90;
    /// Ion ferrique.
    ferric_ion: "Fe3+", 3, Dissolved, [(Iron, 1)], -48.5, -4.7;
    /// Cuivre.
    copper: "Cu", 0, Solid, [(Copper, 1)], 0.0, 0.0;
    /// Ion cuivrique, bleu.
    copper_ion: "Cu2+", 2, Dissolved, [(Copper, 1)], 64.77, 65.49;
    /// Argent.
    silver: "Ag", 0, Solid, [(Silver, 1)], 0.0, 0.0;
    /// Ion argent.
    silver_ion: "Ag+", 1, Dissolved, [(Silver, 1)], 105.579, 77.107;
    /// Ion manganeux.
    manganous_ion: "Mn2+", 2, Dissolved, [(Manganese, 1)], -220.75, -228.1;
    /// Ion permanganate, violet.
    permanganate: "MnO4-", -1, Dissolved, [(Manganese, 1), (Oxygen, 4)], -541.4, -447.2;
    /// Vapeur d'eau.
    steam: "H2O(g)", 0, Gas, [(Hydrogen, 2), (Oxygen, 1)], -241.818, -228.572;
    /// Plomb.
    lead: "Pb", 0, Solid, [(Lead, 1)], 0.0, 0.0;
    /// Dioxyde de plomb.
    lead_dioxide: "PbO2", 0, Solid, [(Lead, 1), (Oxygen, 2)], -277.4, -217.33;
    /// Sulfate de plomb.
    lead_sulfate: "PbSO4", 0, Solid, [(Lead, 1), (Sulfur, 1), (Oxygen, 4)], -919.94, -813.14;
    /// Ion sulfate.
    sulfate: "SO4^2-", -2, Dissolved, [(Sulfur, 1), (Oxygen, 4)], -909.27, -744.53;
    /// Ion hydrogénosulfate.
    hydrogen_sulfate: "HSO4-", -1, Dissolved, [(Hydrogen, 1), (Sulfur, 1), (Oxygen, 4)], -887.34, -755.91;
    /// Acide acétique, celui du vinaigre.
    acetic_acid: "CH3COOH", 0, Dissolved, [(Carbon, 2), (Hydrogen, 4), (Oxygen, 2)], -485.76, -396.46;
    /// Ion acétate.
    acetate: "CH3COO-", -1, Dissolved, [(Carbon, 2), (Hydrogen, 3), (Oxygen, 2)], -486.01, -369.31;
    /// Ammoniac dissous.
    ammonia: "NH3", 0, Dissolved, [(Nitrogen, 1), (Hydrogen, 3)], -80.29, -26.50;
    /// Ion ammonium.
    ammonium: "NH4+", 1, Dissolved, [(Nitrogen, 1), (Hydrogen, 4)], -132.51, -79.31;
    /// Dioxyde de carbone gazeux.
    carbon_dioxide: "CO2", 0, Gas, [(Carbon, 1), (Oxygen, 2)], -393.509, -394.359;
    /// Dioxyde de carbone dissous.
    dissolved_carbon_dioxide: "CO2(aq)", 0, Dissolved, [(Carbon, 1), (Oxygen, 2)], -413.80, -385.98;
    /// Ion hydrogénocarbonate.
    bicarbonate: "HCO3-", -1, Dissolved, [(Hydrogen, 1), (Carbon, 1), (Oxygen, 3)], -691.99, -586.77;
    /// Ion carbonate.
    carbonate: "CO3^2-", -2, Dissolved, [(Carbon, 1), (Oxygen, 3)], -677.14, -527.81;
    /// Ion calcium.
    calcium_ion: "Ca2+", 2, Dissolved, [(Calcium, 1)], -542.83, -553.58;
    /// Calcaire (calcite).
    calcite: "CaCO3", 0, Solid, [(Calcium, 1), (Carbon, 1), (Oxygen, 3)], -1206.92, -1128.79;
    /// Chlorure d'argent.
    silver_chloride: "AgCl", 0, Solid, [(Silver, 1), (Chlorine, 1)], -127.068, -109.789;
    /// Hydroxyde ferreux.
    ferrous_hydroxide: "Fe(OH)2", 0, Solid, [(Iron, 1), (Oxygen, 2), (Hydrogen, 2)], -569.0, -486.5;
    /// Hydroxyde ferrique, la rouille fraîche.
    ferric_hydroxide: "Fe(OH)3", 0, Solid, [(Iron, 1), (Oxygen, 3), (Hydrogen, 3)], -823.0, -696.5;
    /// Oxyde ferrique (hématite).
    ferric_oxide: "Fe2O3", 0, Solid, [(Iron, 2), (Oxygen, 3)], -824.2, -742.2;
    /// Oxyde de magnésium.
    magnesium_oxide: "MgO", 0, Solid, [(Magnesium, 1), (Oxygen, 1)], -601.70, -569.43;
    /// Oxyde d'aluminium.
    aluminium_oxide: "Al2O3", 0, Solid, [(Aluminium, 2), (Oxygen, 3)], -1675.7, -1582.3;
    /// Oxyde de zinc.
    zinc_oxide: "ZnO", 0, Solid, [(Zinc, 1), (Oxygen, 1)], -348.28, -318.30;
    /// Oxyde de cuivre.
    copper_oxide: "CuO", 0, Solid, [(Copper, 1), (Oxygen, 1)], -157.3, -129.7;
    /// Oxyde de lithium.
    lithium_oxide: "Li2O", 0, Solid, [(Lithium, 2), (Oxygen, 1)], -597.94, -561.18;
    /// Peroxyde de sodium, produit du sodium qui brûle dans l'air.
    sodium_peroxide: "Na2O2", 0, Solid, [(Sodium, 2), (Oxygen, 2)], -510.87, -447.7;
    /// Potassium.
    potassium: "K", 0, Solid, [(Potassium, 1)], 0.0, 0.0;
    /// Ion potassium.
    potassium_ion: "K+", 1, Dissolved, [(Potassium, 1)], -252.38, -283.27;
    /// Calcium.
    calcium: "Ca", 0, Solid, [(Calcium, 1)], 0.0, 0.0;
    /// Ion baryum.
    barium_ion: "Ba2+", 2, Dissolved, [(Barium, 1)], -537.64, -560.77;
    /// Nickel.
    nickel: "Ni", 0, Solid, [(Nickel, 1)], 0.0, 0.0;
    /// Ion nickel, vert.
    nickel_ion: "Ni2+", 2, Dissolved, [(Nickel, 1)], -54.0, -45.6;
    /// Cobalt.
    cobalt: "Co", 0, Solid, [(Cobalt, 1)], 0.0, 0.0;
    /// Ion cobalt, rose.
    cobalt_ion: "Co2+", 2, Dissolved, [(Cobalt, 1)], -58.2, -54.4;
    /// Étain.
    tin: "Sn", 0, Solid, [(Tin, 1)], 0.0, 0.0;
    /// Ion stanneux.
    tin_ion: "Sn2+", 2, Dissolved, [(Tin, 1)], -8.8, -27.2;
    /// Cadmium.
    cadmium: "Cd", 0, Solid, [(Cadmium, 1)], 0.0, 0.0;
    /// Ion cadmium.
    cadmium_ion: "Cd2+", 2, Dissolved, [(Cadmium, 1)], -75.90, -77.612;
    /// Ion plomb.
    lead_ion: "Pb2+", 2, Dissolved, [(Lead, 1)], -1.7, -24.43;
    /// Ion bromure.
    bromide: "Br-", -1, Dissolved, [(Bromine, 1)], -121.55, -103.96;
    /// Dibrome dissous, orange.
    bromine: "Br2", 0, Dissolved, [(Bromine, 2)], -2.59, 3.93;
    /// Ion iodure.
    iodide: "I-", -1, Dissolved, [(Iodine, 1)], -55.19, -51.57;
    /// Diiode solide.
    iodine: "I2", 0, Solid, [(Iodine, 2)], 0.0, 0.0;
    /// Diiode dissous, brun.
    dissolved_iodine: "I2(aq)", 0, Dissolved, [(Iodine, 2)], 22.6, 16.40;
    /// Ion fluorure.
    fluoride: "F-", -1, Dissolved, [(Fluorine, 1)], -332.63, -278.79;
    /// Acide fluorhydrique.
    hydrofluoric_acid: "HF", 0, Dissolved, [(Hydrogen, 1), (Fluorine, 1)], -320.08, -296.82;
    /// Ion nitrate.
    nitrate: "NO3-", -1, Dissolved, [(Nitrogen, 1), (Oxygen, 3)], -207.36, -111.25;
    /// Ion sulfite.
    sulfite: "SO3^2-", -2, Dissolved, [(Sulfur, 1), (Oxygen, 3)], -635.5, -486.5;
    /// Ion hydrogénosulfite.
    hydrogen_sulfite: "HSO3-", -1, Dissolved, [(Hydrogen, 1), (Sulfur, 1), (Oxygen, 3)], -626.22, -527.73;
    /// Dioxyde de soufre.
    sulfur_dioxide: "SO2", 0, Gas, [(Sulfur, 1), (Oxygen, 2)], -296.830, -300.194;
    /// Dioxyde de soufre dissous.
    dissolved_sulfur_dioxide: "SO2(aq)", 0, Dissolved, [(Sulfur, 1), (Oxygen, 2)], -322.980, -300.676;
    /// Ion hydrogénosulfure.
    hydrogen_sulfide_ion: "HS-", -1, Dissolved, [(Hydrogen, 1), (Sulfur, 1)], -17.6, 12.08;
    /// Sulfure d'hydrogène.
    hydrogen_sulfide: "H2S", 0, Gas, [(Hydrogen, 2), (Sulfur, 1)], -20.63, -33.56;
    /// Sulfure d'hydrogène dissous.
    dissolved_hydrogen_sulfide: "H2S(aq)", 0, Dissolved, [(Hydrogen, 2), (Sulfur, 1)], -39.7, -27.83;
    /// Ion phosphate.
    phosphate: "PO4^3-", -3, Dissolved, [(Phosphorus, 1), (Oxygen, 4)], -1277.4, -1018.7;
    /// Ion hydrogénophosphate.
    hydrogen_phosphate: "HPO4^2-", -2, Dissolved, [(Hydrogen, 1), (Phosphorus, 1), (Oxygen, 4)], -1292.14, -1089.15;
    /// Ion dihydrogénophosphate.
    dihydrogen_phosphate: "H2PO4-", -1, Dissolved, [(Hydrogen, 2), (Phosphorus, 1), (Oxygen, 4)], -1296.29, -1130.28;
    /// Acide phosphorique.
    phosphoric_acid: "H3PO4", 0, Dissolved, [(Hydrogen, 3), (Phosphorus, 1), (Oxygen, 4)], -1288.34, -1142.54;
    /// Ion hypochlorite, celui de l'eau de Javel.
    hypochlorite: "ClO-", -1, Dissolved, [(Chlorine, 1), (Oxygen, 1)], -107.1, -36.8;
    /// Acide hypochloreux.
    hypochlorous_acid: "HClO", 0, Dissolved, [(Hydrogen, 1), (Chlorine, 1), (Oxygen, 1)], -120.9, -79.9;
    /// Dichlore dissous.
    dissolved_chlorine: "Cl2(aq)", 0, Dissolved, [(Chlorine, 2)], -23.4, 6.94;
    /// Ion chromate, jaune.
    chromate: "CrO4^2-", -2, Dissolved, [(Chromium, 1), (Oxygen, 4)], -881.15, -727.75;
    /// Ion dichromate, orange.
    dichromate: "Cr2O7^2-", -2, Dissolved, [(Chromium, 2), (Oxygen, 7)], -1490.3, -1301.1;
    /// Ammoniac.
    ammonia_gas: "NH3(g)", 0, Gas, [(Nitrogen, 1), (Hydrogen, 3)], -46.11, -16.45;
    /// Ion aluminate.
    aluminate: "Al(OH)4-", -1, Dissolved, [(Aluminium, 1), (Oxygen, 4), (Hydrogen, 4)], -1502.5, -1305.3;
    /// Cuivre entouré d'ammoniac, bleu profond.
    copper_ammine: "Cu(NH3)4^2+", 2, Dissolved, [(Copper, 1), (Nitrogen, 4), (Hydrogen, 12)], -348.5, -111.07;
    /// Argent entouré d'ammoniac.
    silver_ammine: "Ag(NH3)2+", 1, Dissolved, [(Silver, 1), (Nitrogen, 2), (Hydrogen, 6)], -111.29, -17.12;
    /// Zinc entouré d'ammoniac.
    zinc_ammine: "Zn(NH3)4^2+", 2, Dissolved, [(Zinc, 1), (Nitrogen, 4), (Hydrogen, 12)], -533.5, -301.9;
    /// Nickel entouré d'ammoniac.
    nickel_ammine: "Ni(NH3)6^2+", 2, Dissolved, [(Nickel, 1), (Nitrogen, 6), (Hydrogen, 18)], -630.1, -255.7;
    /// Hydroxyde de cuivre, bleu. Enthalpie libre tirée du produit de solubilité 2,2e-20
    /// (OpenStax, *Chemistry 2e*, annexe J), absente des tables NBS.
    copper_hydroxide: "Cu(OH)2", 0, Solid, [(Copper, 1), (Oxygen, 2), (Hydrogen, 2)], -449.8, -361.20;
    /// Hydroxyde de plomb. Enthalpie libre tirée du produit de solubilité 1,2e-15 (même source).
    lead_hydroxide: "Pb(OH)2", 0, Solid, [(Lead, 1), (Oxygen, 2), (Hydrogen, 2)], -515.9, -424.09;
    /// Hydroxyde d'aluminium fraîchement formé. Enthalpie libre tirée du produit de solubilité
    /// 2e-32 (même source).
    aluminium_hydroxide: "Al(OH)3", 0, Solid, [(Aluminium, 1), (Oxygen, 3), (Hydrogen, 3)], -1276.0, -1137.67;
    /// Hydroxyde de zinc.
    zinc_hydroxide: "Zn(OH)2", 0, Solid, [(Zinc, 1), (Oxygen, 2), (Hydrogen, 2)], -643.25, -555.07;
    /// Hydroxyde de magnésium.
    magnesium_hydroxide: "Mg(OH)2", 0, Solid, [(Magnesium, 1), (Oxygen, 2), (Hydrogen, 2)], -924.54, -833.51;
    /// Chaux éteinte.
    calcium_hydroxide: "Ca(OH)2", 0, Solid, [(Calcium, 1), (Oxygen, 2), (Hydrogen, 2)], -986.09, -898.49;
    /// Hydroxyde de nickel.
    nickel_hydroxide: "Ni(OH)2", 0, Solid, [(Nickel, 1), (Oxygen, 2), (Hydrogen, 2)], -529.7, -447.2;
    /// Hydroxyde de cobalt.
    cobalt_hydroxide: "Co(OH)2", 0, Solid, [(Cobalt, 1), (Oxygen, 2), (Hydrogen, 2)], -539.7, -454.3;
    /// Hydroxyde de manganèse.
    manganese_hydroxide: "Mn(OH)2", 0, Solid, [(Manganese, 1), (Oxygen, 2), (Hydrogen, 2)], -695.4, -615.0;
    /// Sulfate de baryum.
    barium_sulfate: "BaSO4", 0, Solid, [(Barium, 1), (Sulfur, 1), (Oxygen, 4)], -1473.2, -1362.2;
    /// Gypse.
    gypsum: "CaSO4.2H2O", 0, Solid, [(Calcium, 1), (Sulfur, 1), (Oxygen, 6), (Hydrogen, 4)], -2022.63, -1797.28;
    /// Carbonate de baryum.
    barium_carbonate: "BaCO3", 0, Solid, [(Barium, 1), (Carbon, 1), (Oxygen, 3)], -1216.3, -1137.6;
    /// Carbonate de zinc.
    zinc_carbonate: "ZnCO3", 0, Solid, [(Zinc, 1), (Carbon, 1), (Oxygen, 3)], -812.78, -731.52;
    /// Carbonate de fer.
    ferrous_carbonate: "FeCO3", 0, Solid, [(Iron, 1), (Carbon, 1), (Oxygen, 3)], -740.57, -666.67;
    /// Carbonate de plomb.
    lead_carbonate: "PbCO3", 0, Solid, [(Lead, 1), (Carbon, 1), (Oxygen, 3)], -699.1, -625.5;
    /// Carbonate de manganèse.
    manganese_carbonate: "MnCO3", 0, Solid, [(Manganese, 1), (Carbon, 1), (Oxygen, 3)], -894.1, -816.7;
    /// Carbonate d'argent.
    silver_carbonate: "Ag2CO3", 0, Solid, [(Silver, 2), (Carbon, 1), (Oxygen, 3)], -505.8, -436.8;
    /// Bromure d'argent.
    silver_bromide: "AgBr", 0, Solid, [(Silver, 1), (Bromine, 1)], -100.37, -96.90;
    /// Iodure d'argent, jaune.
    silver_iodide: "AgI", 0, Solid, [(Silver, 1), (Iodine, 1)], -61.84, -66.19;
    /// Iodure de plomb, jaune vif.
    lead_iodide: "PbI2", 0, Solid, [(Lead, 1), (Iodine, 2)], -175.48, -173.64;
    /// Chlorure de plomb.
    lead_chloride: "PbCl2", 0, Solid, [(Lead, 1), (Chlorine, 2)], -359.41, -314.10;
    /// Fluorine.
    calcium_fluoride: "CaF2", 0, Solid, [(Calcium, 1), (Fluorine, 2)], -1219.6, -1167.3;
    /// Sulfure de zinc.
    zinc_sulfide: "ZnS", 0, Solid, [(Zinc, 1), (Sulfur, 1)], -205.98, -201.29;
    /// Sulfure de cuivre, noir.
    copper_sulfide: "CuS", 0, Solid, [(Copper, 1), (Sulfur, 1)], -53.1, -53.6;
    /// Sulfure de fer, noir.
    ferrous_sulfide: "FeS", 0, Solid, [(Iron, 1), (Sulfur, 1)], -100.0, -100.4;
    /// Sulfure de plomb, noir.
    lead_sulfide: "PbS", 0, Solid, [(Lead, 1), (Sulfur, 1)], -100.4, -98.7;
    /// Sulfure d'argent, celui de l'argent terni.
    silver_sulfide: "Ag2S", 0, Solid, [(Silver, 2), (Sulfur, 1)], -32.59, -40.67;
    /// Sulfure de cadmium, jaune.
    cadmium_sulfide: "CdS", 0, Solid, [(Cadmium, 1), (Sulfur, 1)], -161.9, -156.5;
    /// Sulfure de manganèse.
    manganese_sulfide: "MnS", 0, Solid, [(Manganese, 1), (Sulfur, 1)], -214.2, -218.4;
    /// Phosphate de calcium.
    calcium_phosphate: "Ca3(PO4)2", 0, Solid, [(Calcium, 3), (Phosphorus, 2), (Oxygen, 8)], -4120.8, -3884.7;
    /// Chromate d'argent, rouge brique.
    silver_chromate: "Ag2CrO4", 0, Solid, [(Silver, 2), (Chromium, 1), (Oxygen, 4)], -731.74, -641.76;
    /// Chromate de baryum, jaune.
    barium_chromate: "BaCrO4", 0, Solid, [(Barium, 1), (Chromium, 1), (Oxygen, 4)], -1446.0, -1345.22;
    /// Chaux vive.
    quicklime: "CaO", 0, Solid, [(Calcium, 1), (Oxygen, 1)], -635.09, -604.03;
    /// Magnétite.
    magnetite: "Fe3O4", 0, Solid, [(Iron, 3), (Oxygen, 4)], -1118.4, -1015.4;
    /// Oxyde de plomb.
    lead_oxide: "PbO", 0, Solid, [(Lead, 1), (Oxygen, 1)], -217.32, -187.89;
    /// Oxyde de sodium.
    sodium_oxide: "Na2O", 0, Solid, [(Sodium, 2), (Oxygen, 1)], -414.22, -375.46;
    /// Sel.
    sodium_chloride: "NaCl", 0, Solid, [(Sodium, 1), (Chlorine, 1)], -411.153, -384.138;
    /// Chlorure de potassium.
    potassium_chloride: "KCl", 0, Solid, [(Potassium, 1), (Chlorine, 1)], -436.747, -409.14;
    /// Soude en pastilles.
    sodium_hydroxide: "NaOH", 0, Solid, [(Sodium, 1), (Oxygen, 1), (Hydrogen, 1)], -425.609, -379.494;
    /// Potasse.
    potassium_hydroxide: "KOH", 0, Solid, [(Potassium, 1), (Oxygen, 1), (Hydrogen, 1)], -424.764, -379.08;
    /// Chlorure de calcium.
    calcium_chloride: "CaCl2", 0, Solid, [(Calcium, 1), (Chlorine, 2)], -795.8, -748.1;
    /// Carbonate de sodium.
    sodium_carbonate: "Na2CO3", 0, Solid, [(Sodium, 2), (Carbon, 1), (Oxygen, 3)], -1130.68, -1044.44;
    /// Bicarbonate de sodium.
    sodium_bicarbonate: "NaHCO3", 0, Solid, [(Sodium, 1), (Hydrogen, 1), (Carbon, 1), (Oxygen, 3)], -950.81, -851.0;
    /// Chlorure d'ammonium.
    ammonium_chloride: "NH4Cl", 0, Solid, [(Nitrogen, 1), (Hydrogen, 4), (Chlorine, 1)], -314.43, -202.87;
    /// Nitrate d'ammonium.
    ammonium_nitrate: "NH4NO3", 0, Solid, [(Nitrogen, 2), (Hydrogen, 4), (Oxygen, 3)], -365.56, -183.87;
    /// Salpêtre.
    potassium_nitrate: "KNO3", 0, Solid, [(Potassium, 1), (Nitrogen, 1), (Oxygen, 3)], -494.63, -394.86;
    /// Nitrate d'argent.
    silver_nitrate: "AgNO3", 0, Solid, [(Silver, 1), (Nitrogen, 1), (Oxygen, 3)], -124.39, -33.41;
    /// Permanganate de potassium.
    potassium_permanganate: "KMnO4", 0, Solid, [(Potassium, 1), (Manganese, 1), (Oxygen, 4)], -837.2, -737.6;
    /// Iodure de potassium.
    potassium_iodide: "KI", 0, Solid, [(Potassium, 1), (Iodine, 1)], -327.900, -324.892;
    /// Sulfate de cuivre en cristaux bleus.
    blue_vitriol: "CuSO4.5H2O", 0, Solid, [(Copper, 1), (Sulfur, 1), (Oxygen, 9), (Hydrogen, 10)], -2279.65, -1879.745;
    /// Sulfate de fer en cristaux verts.
    green_vitriol: "FeSO4.7H2O", 0, Solid, [(Iron, 1), (Sulfur, 1), (Oxygen, 11), (Hydrogen, 14)], -3014.57, -2509.87;
    /// Sel d'Epsom.
    epsomite: "MgSO4.7H2O", 0, Solid, [(Magnesium, 1), (Sulfur, 1), (Oxygen, 11), (Hydrogen, 14)], -3388.71, -2871.5;
    /// Sulfate de sodium.
    sodium_sulfate: "Na2SO4", 0, Solid, [(Sodium, 2), (Sulfur, 1), (Oxygen, 4)], -1387.08, -1270.16;
    /// Phosphate de fer d'une batterie. Pour les quatre composés de batterie au lithium,
    /// l'énergie est comptée depuis le lithium et la structure vide (FePO₄ ou C₆) : elle ne
    /// sert qu'entre eux. Paliers à 3,42 V et 0,10 V du lithium ; entropie négligée.
    iron_phosphate: "FePO4", 0, Solid, [(Iron, 1), (Phosphorus, 1), (Oxygen, 4)], 0.0, 0.0;
    /// Phosphate de fer rempli de lithium.
    lithium_iron_phosphate: "LiFePO4", 0, Solid, [(Iron, 1), (Lithium, 1), (Phosphorus, 1), (Oxygen, 4)], -329.98, -329.98;
    /// Graphite.
    graphite: "C6", 0, Solid, [(Carbon, 6)], 0.0, 0.0;
    /// Graphite rempli de lithium.
    lithiated_graphite: "LiC6", 0, Solid, [(Carbon, 6), (Lithium, 1)], -9.65, -9.65;
}

impl Compound {
    /// Formule, sans indices ni exposants.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// Charge, en charges élémentaires.
    pub fn charge(&self) -> i32 {
        self.charge
    }

    /// État.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Nombre d'atomes de l'élément.
    pub fn atoms(&self, element: Element) -> u32 {
        (self.atoms.iter())
            .find(|(e, _)| *e == element)
            .map_or(0, |(_, n)| *n)
    }

    /// Éléments présents.
    pub(crate) fn elements(&self) -> impl Iterator<Item = Element> {
        self.atoms.iter().map(|(e, _)| *e)
    }

    /// Masse molaire, en kg/mol.
    pub fn molar_mass(&self) -> f64 {
        (self.atoms.iter())
            .map(|(e, n)| f64::from(*n) * e.molar_mass())
            .sum()
    }

    /// Nombre d'oxydation de l'élément, moyen s'il a plusieurs atomes. `None` s'il est
    /// absent, ou si la formule ne suffit pas à le fixer.
    pub fn oxidation_number(&self, element: Element) -> Option<f64> {
        oxidation::number(self.atoms, self.charge, element)
    }

    /// Enthalpie de formation, en J/mol, prise indépendante de la température.
    pub fn enthalpy(&self) -> f64 {
        self.enthalpy
    }

    /// Enthalpie libre de formation à `t` (K), en J/mol : enthalpie et entropie de formation
    /// prises constantes.
    pub fn gibbs(&self, t: f64) -> f64 {
        self.enthalpy - (self.enthalpy - self.gibbs) * t / TABLES
    }
}
