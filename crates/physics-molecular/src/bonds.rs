//! Énergies des liaisons : enthalpies moyennes usuelles (kJ/mol), **écrites de mémoire**.
//! Pour une paire absente, la relation de Pauling : moyenne géométrique des liaisons entre
//! atomes identiques, plus `96,5 Δχ²`.

use crate::Element;

/// (premier, second, simple, double, triple) ; 0 : pas de valeur.
const TABLE: &[(&str, &str, f64, f64, f64)] = &[
    ("H", "H", 436.0, 0.0, 0.0),
    ("H", "C", 413.0, 0.0, 0.0),
    ("H", "N", 391.0, 0.0, 0.0),
    ("H", "O", 463.0, 0.0, 0.0),
    ("H", "F", 565.0, 0.0, 0.0),
    ("H", "Cl", 431.0, 0.0, 0.0),
    ("H", "Br", 366.0, 0.0, 0.0),
    ("H", "I", 299.0, 0.0, 0.0),
    ("H", "S", 339.0, 0.0, 0.0),
    ("H", "Si", 323.0, 0.0, 0.0),
    ("H", "P", 322.0, 0.0, 0.0),
    ("C", "C", 347.0, 614.0, 839.0),
    ("C", "N", 293.0, 615.0, 891.0),
    ("C", "O", 358.0, 745.0, 1072.0),
    ("C", "F", 485.0, 0.0, 0.0),
    ("C", "Cl", 339.0, 0.0, 0.0),
    ("C", "Br", 276.0, 0.0, 0.0),
    ("C", "I", 240.0, 0.0, 0.0),
    ("C", "S", 259.0, 577.0, 0.0),
    ("C", "Si", 318.0, 0.0, 0.0),
    ("N", "N", 163.0, 418.0, 945.0),
    ("N", "O", 201.0, 607.0, 0.0),
    ("N", "F", 272.0, 0.0, 0.0),
    ("O", "O", 146.0, 498.0, 0.0),
    ("O", "F", 190.0, 0.0, 0.0),
    ("O", "S", 265.0, 523.0, 0.0),
    ("O", "P", 335.0, 544.0, 0.0),
    ("O", "Si", 452.0, 0.0, 0.0),
    ("F", "F", 158.0, 0.0, 0.0),
    ("F", "S", 327.0, 0.0, 0.0),
    ("Cl", "Cl", 242.0, 0.0, 0.0),
    ("Br", "Br", 193.0, 0.0, 0.0),
    ("I", "I", 151.0, 0.0, 0.0),
    ("S", "S", 266.0, 425.0, 0.0),
    ("Na", "Cl", 412.0, 0.0, 0.0),
    ("Na", "F", 519.0, 0.0, 0.0),
    ("K", "Cl", 423.0, 0.0, 0.0),
    ("Li", "F", 577.0, 0.0, 0.0),
    ("Mg", "O", 394.0, 0.0, 0.0),
];

/// Énergie pour rompre la liaison d'ordre `order` entre ces éléments, kJ/mol.
pub(crate) fn dissociation(a: &Element, b: &Element, order: u32) -> f64 {
    let found = TABLE.iter().find(|row| {
        (row.0, row.1) == (a.symbol, b.symbol) || (row.0, row.1) == (b.symbol, a.symbol)
    });
    if let Some(row) = found {
        let value = [row.2, row.3, row.4][order as usize - 1];
        if value > 0.0 {
            return value;
        }
    }
    let single = found.map_or_else(
        || {
            let gap = a.electronegativity - b.electronegativity;
            (a.bond * b.bond).sqrt() + 96.5 * gap * gap
        },
        |row| row.2,
    );
    // Sans valeur : une liaison multiple vaut 1,7 ou 2,4 fois la simple.
    single * [1.0, 1.7, 2.4][order as usize - 1]
}
