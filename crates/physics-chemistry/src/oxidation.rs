//! Nombres d'oxydation.

use crate::Element;

/// Nombre usuel d'un élément dans un composé, du plus prioritaire au moins prioritaire.
const USUAL: [(Element, f64); 14] = [
    (Element::Fluorine, -1.0),
    (Element::Lithium, 1.0),
    (Element::Potassium, 1.0),
    (Element::Sodium, 1.0),
    (Element::Magnesium, 2.0),
    (Element::Calcium, 2.0),
    (Element::Barium, 2.0),
    (Element::Aluminium, 3.0),
    (Element::Phosphorus, 5.0),
    (Element::Hydrogen, 1.0),
    (Element::Oxygen, -2.0),
    (Element::Chlorine, -1.0),
    (Element::Bromine, -1.0),
    (Element::Iodine, -1.0),
];

/// Nombre d'oxydation moyen d'`element`. L'élément le moins prioritaire équilibre la charge ;
/// `None` s'il est absent, ou si deux éléments sans nombre usuel se la partagent.
pub(crate) fn number(atoms: &[(Element, u32)], charge: i32, element: Element) -> Option<f64> {
    let count = |e: Element| -> u32 {
        (atoms.iter())
            .filter(|(a, _)| *a == e)
            .map(|(_, n)| n)
            .sum()
    };
    if count(element) == 0 {
        return None;
    }
    let mut known: Vec<(Element, f64)> =
        (USUAL.into_iter()).filter(|(e, _)| count(*e) > 0).collect();
    let mut others = (atoms.iter()).filter(|(e, n)| *n > 0 && USUAL.iter().all(|(u, _)| u != e));
    let last = match others.next() {
        Some((e, _)) => *e,
        None => known.pop()?.0,
    };
    if others.next().is_some() {
        return None;
    }
    if element != last {
        return known.iter().find(|(e, _)| *e == element).map(|(_, x)| *x);
    }
    let rest: f64 = known.iter().map(|(e, x)| f64::from(count(*e)) * x).sum();
    Some((f64::from(charge) - rest) / f64::from(count(last)))
}
