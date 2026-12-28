//! Couples d'oxydant et de réducteur, et réactions où ils échangent des électrons.

use crate::change::{Change, add, total};
use crate::{ChemistryError, Compound, Element, FARADAY, GAS_CONSTANT, Phase};

/// Oxydant et réducteur reliés par `oxydant + n e⁻ → réducteur`, équilibrée avec de l'eau et
/// des ions H⁺.
#[derive(Debug, Clone, PartialEq)]
pub struct Couple {
    oxidized: Compound,
    reduced: Compound,
    /// Moles formées par la réduction ; négatives pour ce qui est consommé.
    terms: Vec<(Compound, f64)>,
    electrons: u32,
}

fn common(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { common(b, a % b) }
}

impl Couple {
    /// Équilibre la demi-réaction : l'élément qui change de nombre d'oxydation, puis
    /// l'oxygène avec H₂O, l'hydrogène avec H⁺ et la charge avec des électrons. Refusée si
    /// les deux composés n'ont pas les mêmes autres éléments, ou si `oxidized` ne gagne pas
    /// d'électrons.
    pub fn new(oxidized: Compound, reduced: Compound) -> Result<Self, ChemistryError> {
        Self::balance(oxidized, reduced, None)
    }

    /// Comme [`Couple::new`], quand un ion s'ajoute à l'un des deux solides : le sulfate d'une
    /// batterie au plomb, le lithium d'une batterie au lithium.
    pub fn with_ion(
        oxidized: Compound,
        reduced: Compound,
        ion: Compound,
    ) -> Result<Self, ChemistryError> {
        Self::balance(oxidized, reduced, Some(ion))
    }

    fn balance(
        oxidized: Compound,
        reduced: Compound,
        ion: Option<Compound>,
    ) -> Result<Self, ChemistryError> {
        let plain = |e: &Element| !matches!(e, Element::Hydrogen | Element::Oxygen);
        let key = (oxidized.elements().find(plain))
            .or_else(|| {
                [Element::Oxygen, Element::Hydrogen]
                    .into_iter()
                    .find(|e| oxidized.atoms(*e) > 0 && reduced.atoms(*e) > 0)
            })
            .ok_or(ChemistryError::Unbalanced)?;
        let [a, b] = [oxidized.atoms(key), reduced.atoms(key)];
        if a == 0 || b == 0 {
            return Err(ChemistryError::Unbalanced);
        }
        let shared = common(a, b);
        let [taken, given] = [f64::from(b / shared), f64::from(a / shared)];
        let bare =
            |e: Element| taken * f64::from(oxidized.atoms(e)) - given * f64::from(reduced.atoms(e));
        // Ions rendus à la solution ; négatif s'ils sont pris.
        let released = (ion.and_then(|ion| Some((ion, ion.elements().find(plain)?))))
            .map_or(0.0, |(ion, own)| bare(own) / f64::from(ion.atoms(own)));
        let excess =
            |e: Element| bare(e) - released * ion.map_or(0.0, |ion| f64::from(ion.atoms(e)));
        if (oxidized.elements().chain(reduced.elements())).any(|e| plain(&e) && excess(e) != 0.0) {
            return Err(ChemistryError::Unbalanced);
        }
        let water = excess(Element::Oxygen);
        let protons = 2.0 * water - excess(Element::Hydrogen);
        let mut terms = vec![(oxidized, -taken)];
        add(&mut terms, reduced, given);
        if let Some(ion) = ion {
            add(&mut terms, ion, released);
        }
        add(&mut terms, Compound::proton(), -protons);
        add(&mut terms, Compound::water(), water);
        let electrons = -total(&terms, |c| f64::from(c.charge()));
        if electrons < 1.0 {
            return Err(ChemistryError::InvalidInput(
                "oxydant puis réducteur du même couple",
            ));
        }
        Ok(Self {
            oxidized,
            reduced,
            terms,
            electrons: electrons as u32,
        })
    }

    /// L'oxydant.
    pub fn oxidized(&self) -> Compound {
        self.oxidized
    }

    /// Le réducteur.
    pub fn reduced(&self) -> Compound {
        self.reduced
    }

    /// Électrons échangés par la demi-réaction écrite avec [`Couple::terms`].
    pub fn electrons(&self) -> u32 {
        self.electrons
    }

    /// Moles formées (positives) ou consommées (négatives) par la réduction.
    pub fn terms(&self) -> &[(Compound, f64)] {
        &self.terms
    }

    /// Potentiel standard à `t` (K), en V, par rapport à l'électrode standard à hydrogène à
    /// la même température.
    pub fn standard_potential(&self, t: f64) -> f64 {
        -total(&self.terms, |c| c.gibbs(t)) / (f64::from(self.electrons) * FARADAY)
    }

    /// Potentiel d'équilibre à `t` (K), en V, par la loi de Nernst. `activity` n'est demandée
    /// que pour ce qui est dissous : c'est la concentration en mol/L.
    pub fn potential(&self, t: f64, activity: impl Fn(&Compound) -> f64) -> f64 {
        let dissolved: f64 = (self.terms.iter())
            .filter(|(c, _)| c.phase() == Phase::Dissolved)
            .map(|(c, n)| n * activity(c).ln())
            .sum();
        self.standard_potential(t)
            - GAS_CONSTANT * t / (f64::from(self.electrons) * FARADAY) * dissolved
    }
}

/// Réaction où l'oxydant d'un couple prend les électrons du réducteur d'un autre.
#[derive(Debug, Clone, PartialEq)]
pub struct Redox {
    terms: Vec<(Compound, f64)>,
    electrons: u32,
}

impl Redox {
    /// L'oxydant de `gains` réagit avec le réducteur de `loses`. Permise dans les deux sens :
    /// le signe de [`Redox::voltage`] dit lequel est spontané.
    pub fn new(gains: &Couple, loses: &Couple) -> Result<Self, ChemistryError> {
        let shared = common(gains.electrons, loses.electrons);
        let electrons = gains.electrons / shared * loses.electrons;
        let mut terms = Vec::new();
        for (couple, sign) in [(gains, 1.0), (loses, -1.0)] {
            let times = sign * f64::from(electrons / couple.electrons);
            for (compound, n) in &couple.terms {
                add(&mut terms, *compound, times * n);
            }
        }
        if terms.is_empty() {
            return Err(ChemistryError::InvalidInput("deux couples différents"));
        }
        Ok(Self { terms, electrons })
    }

    /// La même réaction écrite pour une eau basique : OH⁻ et H₂O remplacent H⁺.
    pub fn in_base(mut self) -> Self {
        let protons: f64 = (self.terms.iter())
            .filter(|(c, _)| *c == Compound::proton())
            .map(|(_, n)| n)
            .sum();
        add(&mut self.terms, Compound::proton(), -protons);
        add(&mut self.terms, Compound::water(), protons);
        add(&mut self.terms, Compound::hydroxide(), -protons);
        self
    }

    /// Moles formées (positives) ou consommées (négatives) par mole d'avancement.
    pub fn terms(&self) -> &[(Compound, f64)] {
        &self.terms
    }

    /// Moles d'électrons échangées par mole d'avancement.
    pub fn electrons(&self) -> u32 {
        self.electrons
    }

    /// Tension standard à `t` (K), en V ; positive si la réaction est spontanée quand tout
    /// ce qui est dissous est à 1 mol/L.
    pub fn voltage(&self, t: f64) -> f64 {
        -total(&self.terms, |c| c.gibbs(t)) / (f64::from(self.electrons) * FARADAY)
    }

    /// Chaleur dégagée sans travail électrique, en J par mole d'avancement.
    pub fn heat(&self) -> f64 {
        self.change().heat()
    }

    /// Logarithme népérien de la constante d'équilibre à `t` (K) : elle-même dépasse parfois
    /// les nombres représentables.
    pub fn ln_equilibrium_constant(&self, t: f64) -> f64 {
        f64::from(self.electrons) * FARADAY * self.voltage(t) / (GAS_CONSTANT * t)
    }

    /// La réaction, sans compter les électrons.
    pub fn change(&self) -> Change {
        Change::from_terms(self.terms.clone())
    }

    /// Équation écrite, par exemple `Zn + Cu2+ -> Cu + Zn2+`.
    pub fn equation(&self) -> String {
        self.change().equation()
    }
}
