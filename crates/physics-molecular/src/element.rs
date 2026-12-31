//! Les atomes : numéro, masse, électrons rangés en sous-couches.
//!
//! Masses atomiques (IUPAC), énergies de première ionisation (NIST ASD), électronégativités
//! de Pauling, enthalpies d'atomisation et énergies de liaison simple entre deux atomes
//! identiques : **écrites de mémoire**, non relues à la source.

/// Un élément chimique.
#[derive(Debug, PartialEq)]
pub struct Element {
    /// Symbole, comme `C` ou `Na`.
    pub symbol: &'static str,
    /// Nom en français, en majuscules sans accent pour l'affichage.
    pub name: &'static str,
    /// Numéro atomique : nombre de protons, et d'électrons de l'atome neutre.
    pub number: u32,
    /// Masse atomique, u.
    pub mass: f64,
    /// Énergie de première ionisation, eV.
    pub ionization: f64,
    /// Nombres de liaisons possibles de l'atome neutre, en croissant ; vide pour un gaz
    /// noble.
    pub valences: &'static [u32],
    /// Vrai pour les métaux : pas d'hydrogènes ajoutés d'office, liaisons métalliques ou
    /// de coordination.
    pub metal: bool,
    /// Électronégativité de Pauling ; 0 si elle n'est pas définie.
    pub electronegativity: f64,
    /// Enthalpie pour obtenir un atome gazeux depuis le corps simple, kJ/mol.
    pub atomization: f64,
    /// Énergie d'une liaison simple entre deux atomes de cet élément, kJ/mol.
    pub bond: f64,
}

macro_rules! elements {
    ($($symbol:literal $name:literal $number:literal $mass:literal $ion:literal $valences:expr,
       $metal:literal $chi:literal $atom:literal $bond:literal;)*) => {
        &[$(Element {
            symbol: $symbol,
            name: $name,
            number: $number,
            mass: $mass,
            ionization: $ion,
            valences: &$valences,
            metal: $metal,
            electronegativity: $chi,
            atomization: $atom,
            bond: $bond,
        }),*]
    };
}

/// Les éléments proposés. Les lanthanides, les actinides et les éléments rares ou
/// radioactifs ne le sont pas.
pub static ELEMENTS: &[Element] = elements![
    "H" "HYDROGENE" 1 1.008 13.598 [1], false 2.20 218.0 436.0;
    "He" "HELIUM" 2 4.0026 24.587 [], false 0.0 0.0 0.0;
    "Li" "LITHIUM" 3 6.94 5.392 [1], true 0.98 159.0 105.0;
    "Be" "BERYLLIUM" 4 9.0122 9.323 [2], true 1.57 324.0 208.0;
    "B" "BORE" 5 10.81 8.298 [3], false 2.04 563.0 293.0;
    "C" "CARBONE" 6 12.011 11.260 [4], false 2.55 716.7 347.0;
    "N" "AZOTE" 7 14.007 14.534 [3], false 3.04 472.7 163.0;
    "O" "OXYGENE" 8 15.999 13.618 [2], false 3.44 249.2 146.0;
    "F" "FLUOR" 9 18.998 17.423 [1], false 3.98 79.4 158.0;
    "Ne" "NEON" 10 20.180 21.565 [], false 0.0 0.0 0.0;
    "Na" "SODIUM" 11 22.990 5.139 [1], true 0.93 107.0 75.0;
    "Mg" "MAGNESIUM" 12 24.305 7.646 [2], true 1.31 147.0 129.0;
    "Al" "ALUMINIUM" 13 26.982 5.986 [3], true 1.61 330.0 186.0;
    "Si" "SILICIUM" 14 28.085 8.152 [4], false 1.90 450.0 226.0;
    "P" "PHOSPHORE" 15 30.974 10.487 [3, 5], false 2.19 316.0 201.0;
    "S" "SOUFRE" 16 32.06 10.360 [2, 4, 6], false 2.58 277.0 266.0;
    "Cl" "CHLORE" 17 35.45 12.968 [1], false 3.16 121.3 242.0;
    "Ar" "ARGON" 18 39.95 15.760 [], false 0.0 0.0 0.0;
    "K" "POTASSIUM" 19 39.098 4.341 [1], true 0.82 89.0 53.0;
    "Ca" "CALCIUM" 20 40.078 6.113 [2], true 1.00 178.0 105.0;
    "Sc" "SCANDIUM" 21 44.956 6.561 [3], true 1.36 378.0 163.0;
    "Ti" "TITANE" 22 47.867 6.828 [4], true 1.54 473.0 143.0;
    "V" "VANADIUM" 23 50.942 6.746 [3, 5], true 1.63 515.0 269.0;
    "Cr" "CHROME" 24 51.996 6.767 [3, 6], true 1.66 397.0 152.0;
    "Mn" "MANGANESE" 25 54.938 7.434 [2, 4, 7], true 1.55 281.0 100.0;
    "Fe" "FER" 26 55.845 7.902 [2, 3, 6], true 1.83 416.0 118.0;
    "Co" "COBALT" 27 58.933 7.881 [2, 3], true 1.88 425.0 127.0;
    "Ni" "NICKEL" 28 58.693 7.640 [2, 4], true 1.91 430.0 204.0;
    "Cu" "CUIVRE" 29 63.546 7.726 [1, 2], true 1.90 338.0 201.0;
    "Zn" "ZINC" 30 65.38 9.394 [2], true 1.65 130.0 29.0;
    "Ge" "GERMANIUM" 32 72.630 7.899 [4], false 2.01 372.0 188.0;
    "As" "ARSENIC" 33 74.922 9.789 [3, 5], false 2.18 302.0 146.0;
    "Se" "SELENIUM" 34 78.971 9.752 [2, 4, 6], false 2.55 227.0 172.0;
    "Br" "BROME" 35 79.904 11.814 [1], false 2.96 111.9 193.0;
    "Kr" "KRYPTON" 36 83.798 14.000 [], false 0.0 0.0 0.0;
    "Zr" "ZIRCONIUM" 40 91.224 6.634 [4], true 1.33 609.0 298.0;
    "Mo" "MOLYBDENE" 42 95.95 7.092 [4, 6], true 2.16 658.0 436.0;
    "Pd" "PALLADIUM" 46 106.42 8.337 [2, 4], true 2.20 377.0 100.0;
    "Ag" "ARGENT" 47 107.868 7.576 [1], true 1.93 285.0 163.0;
    "Sn" "ETAIN" 50 118.71 7.344 [2, 4], true 1.96 301.0 187.0;
    "I" "IODE" 53 126.90 10.451 [1], false 2.66 106.8 151.0;
    "Xe" "XENON" 54 131.29 12.130 [2, 4, 6], false 2.60 0.0 0.0;
    "W" "TUNGSTENE" 74 183.84 7.864 [4, 6], true 2.36 849.0 666.0;
    "Pt" "PLATINE" 78 195.08 8.959 [2, 4], true 2.28 565.0 307.0;
    "Au" "OR" 79 196.967 9.226 [1, 3], true 2.54 366.0 226.0;
    "Pb" "PLOMB" 82 207.2 7.417 [2, 4], true 2.33 195.0 87.0;
];

/// Sous-couches dans l'ordre de remplissage de Madelung : (couche, lettre, places).
const SUBSHELLS: [(u32, char, u32); 15] = [
    (1, 'S', 2),
    (2, 'S', 2),
    (2, 'P', 6),
    (3, 'S', 2),
    (3, 'P', 6),
    (4, 'S', 2),
    (3, 'D', 10),
    (4, 'P', 6),
    (5, 'S', 2),
    (4, 'D', 10),
    (5, 'P', 6),
    (6, 'S', 2),
    (4, 'F', 14),
    (5, 'D', 10),
    (6, 'P', 6),
];

/// Exceptions à cet ordre : (numéro, sous-couche s et ses électrons, sous-couche d).
/// Un électron (ou deux) passe de `s` à `d`.
const MOVED: [(u32, u32, u32); 7] = [
    (24, 4, 1),
    (29, 4, 1),
    (42, 5, 1),
    (46, 5, 2),
    (47, 5, 1),
    (78, 6, 1),
    (79, 6, 1),
];

impl Element {
    /// L'élément de ce symbole, s'il est proposé.
    pub fn find(symbol: &str) -> Option<&'static Self> {
        ELEMENTS.iter().find(|e| e.symbol == symbol)
    }

    /// Sous-couches occupées : (couche, lettre, électrons).
    pub fn configuration(&self) -> Vec<(u32, char, u32)> {
        let mut left = self.number;
        let mut filled: Vec<(u32, char, u32)> = SUBSHELLS
            .iter()
            .map_while(|&(shell, letter, room)| {
                let here = left.min(room);
                left -= here;
                (here > 0).then_some((shell, letter, here))
            })
            .collect();
        if let Some(&(_, s, count)) = MOVED.iter().find(|m| m.0 == self.number) {
            for entry in &mut filled {
                if entry.0 == s && entry.1 == 'S' {
                    entry.2 -= count;
                } else if entry.0 == s - 1 && entry.1 == 'D' {
                    entry.2 += count;
                }
            }
            filled.retain(|e| e.2 > 0);
        }
        filled
    }

    /// Électrons de la couche externe, ceux qui font les liaisons.
    pub fn outer_electrons(&self) -> u32 {
        let filled = self.configuration();
        let outer = filled.iter().map(|&(shell, ..)| shell).max().unwrap_or(0);
        filled
            .iter()
            .filter(|&&(shell, ..)| shell == outer)
            .map(|&(.., count)| count)
            .sum()
    }

    /// Nombres de liaisons possibles avec la charge `charge`. Un non-métal chargé se lie
    /// comme l'élément qui a autant d'électrons (`N⁺` comme C, `O⁻` comme F) ; un métal
    /// garde les siennes.
    pub fn valences_when(&'static self, charge: i32) -> &'static [u32] {
        if charge == 0 || self.metal {
            return self.valences;
        }
        let electrons = i64::from(self.number) - i64::from(charge);
        ELEMENTS
            .iter()
            .find(|e| i64::from(e.number) == electrons)
            .filter(|e| !e.metal || e.symbol == "Al")
            .map_or(&[], |e| e.valences)
    }
}
