//! Atomes et molécules, calculés dans le **référentiel de la molécule** : origine à son
//! centre de masse, sans translation ni rotation d'ensemble au départ. Aucun couplage avec
//! les corps macroscopiques de `engine-core` (ADR 0059).
//!
//! Modèle : dynamique moléculaire **classique** avec le champ de forces universel UFF et
//! des charges partielles. Les atomes sont des points massiques ; la mécanique quantique
//! n'est pas résolue, seuls le nombre d'électrons et leur rangement en sous-couches fixent
//! les liaisons possibles et la forme. En mouvement réactif, les liaisons cassent et se
//! forment. La molécule sert à définir un corps : [`analyse`] juge sa stabilité et
//! [`matter`] donne son comportement. Voir
//! `.agents/knowledge/physics/molecular/molecules.md`.

mod bonds;
mod charges;
mod dynamics;
mod element;
mod forcefield;
mod joback;
mod material;
mod molecule;
mod stability;

pub use dynamics::{Dynamics, frequencies, relax};
pub use element::{ELEMENTS, Element};
pub use forcefield::{Energy, charges, energy};
pub use material::{Class, Matter, Method, State, matter};
pub use molecule::{Atom, Bond, Error, MAX_ATOMS, Molecule};
pub use stability::{Stability, Verdict, analyse, breaking_temperature};

/// Un ångström, m.
pub const ANGSTROM: f64 = 1e-10;
/// Une femtoseconde, s.
pub const FEMTOSECOND: f64 = 1e-15;
/// Constante d'Avogadro, mol⁻¹ (SI 2019, exacte).
pub const AVOGADRO: f64 = 6.022_140_76e23;
/// Constante de Boltzmann, J/K (SI 2019, exacte).
pub const BOLTZMANN: f64 = 1.380_649e-23;
/// Une kilocalorie par mole, en joules par molécule.
pub const KCAL_PER_MOL: f64 = 4184.0 / AVOGADRO;
/// Unité de masse atomique, kg (CODATA 2018).
pub const DALTON: f64 = 1.660_539_066_6e-27;

#[cfg(test)]
mod tests;
