//! Mélange dans l'eau à l'équilibre : acides et bases, solides qui se forment ou se
//! dissolvent, gaz qui s'échappent, et toute réaction ajoutée.

use std::sync::OnceLock;

use crate::change::add;
use crate::{Change, ChemistryError, Compound, Couple, Element, GAS_CONSTANT, Phase, Redox};

/// Tours au plus sur l'ensemble des réactions.
const SWEEPS: usize = 2_000;
/// Plus petite distance à l'épuisement, en part de l'avancement possible.
const LEAST: f64 = 1e-290;
/// Moles sous lesquelles un corps n'est plus suivi avec précision.
const TRACE: f64 = 1e-20;
/// Moles d'eau par mètre cube.
const WATER: f64 = 55.3e3;

/// Ions et molécules dont les autres composés sont faits : un par élément et par nombre
/// d'oxydation.
const BASES: [Compound; 35] = [
    Compound::lithium_ion(),
    Compound::sodium_ion(),
    Compound::potassium_ion(),
    Compound::magnesium_ion(),
    Compound::calcium_ion(),
    Compound::barium_ion(),
    Compound::aluminium_ion(),
    Compound::zinc_ion(),
    Compound::ferrous_ion(),
    Compound::ferric_ion(),
    Compound::copper_ion(),
    Compound::silver_ion(),
    Compound::manganous_ion(),
    Compound::nickel_ion(),
    Compound::cobalt_ion(),
    Compound::tin_ion(),
    Compound::cadmium_ion(),
    Compound::lead_ion(),
    Compound::ammonia(),
    Compound::chloride(),
    Compound::bromide(),
    Compound::iodide(),
    Compound::fluoride(),
    Compound::hypochlorite(),
    Compound::nitrate(),
    Compound::carbonate(),
    Compound::acetate(),
    Compound::sulfate(),
    Compound::sulfite(),
    Compound::hydrogen_sulfide_ion(),
    Compound::phosphate(),
    Compound::chromate(),
    Compound::permanganate(),
    // Formes dissoutes, sans charge, d'un corps simple.
    Compound::dissolved_iodine(),
    Compound::bromine(),
];

/// Matériaux d'électrode : leur énergie n'est comptée qu'entre eux.
const ELECTRODES: [Compound; 4] = [
    Compound::iron_phosphate(),
    Compound::lithium_iron_phosphate(),
    Compound::graphite(),
    Compound::lithiated_graphite(),
];

/// Oxydes et cristaux qui se dissolvent mais ne se déposent pas dans l'eau froide : il s'y
/// forme d'abord l'hydroxyde ou le précipité frais.
const AGED: [Compound; 9] = [
    Compound::ferric_oxide(),
    Compound::magnetite(),
    Compound::magnesium_oxide(),
    Compound::aluminium_oxide(),
    Compound::zinc_oxide(),
    Compound::copper_oxide(),
    Compound::lead_oxide(),
    Compound::sodium_peroxide(),
    Compound::lead_dioxide(),
];

/// Couples qui échangent vite leurs électrons. Les autres (nitrate, sulfate, acétate) sont
/// lents dans l'eau froide : les permettre donnerait des réactions qu'on n'observe pas.
const COUPLES: [[Compound; 2]; 16] = [
    [Compound::magnesium_ion(), Compound::magnesium()],
    [Compound::aluminium_ion(), Compound::aluminium()],
    [Compound::zinc_ion(), Compound::zinc()],
    [Compound::ferrous_ion(), Compound::iron()],
    [Compound::cadmium_ion(), Compound::cadmium()],
    [Compound::cobalt_ion(), Compound::cobalt()],
    [Compound::nickel_ion(), Compound::nickel()],
    [Compound::tin_ion(), Compound::tin()],
    [Compound::lead_ion(), Compound::lead()],
    [Compound::copper_ion(), Compound::copper()],
    [Compound::silver_ion(), Compound::silver()],
    [Compound::ferric_ion(), Compound::ferrous_ion()],
    [Compound::permanganate(), Compound::manganous_ion()],
    [Compound::dissolved_iodine(), Compound::iodide()],
    [Compound::bromine(), Compound::bromide()],
    [Compound::hypochlorite(), Compound::chloride()],
];

/// Métaux que l'eau peut attaquer en donnant du dihydrogène, du plus vif au plus lent.
const ATTACKED: [[Compound; 2]; 13] = [
    [Compound::lithium_ion(), Compound::lithium()],
    [Compound::potassium_ion(), Compound::potassium()],
    [Compound::calcium_ion(), Compound::calcium()],
    [Compound::sodium_ion(), Compound::sodium()],
    [Compound::magnesium_ion(), Compound::magnesium()],
    [Compound::aluminium_ion(), Compound::aluminium()],
    [Compound::zinc_ion(), Compound::zinc()],
    [Compound::ferrous_ion(), Compound::iron()],
    [Compound::cadmium_ion(), Compound::cadmium()],
    [Compound::cobalt_ion(), Compound::cobalt()],
    [Compound::nickel_ion(), Compound::nickel()],
    [Compound::tin_ion(), Compound::tin()],
    [Compound::lead_ion(), Compound::lead()],
];

/// Vrai si l'eau de ce pH attaque vite ce métal : les quatre premiers toujours, les autres
/// dans un acide, et l'aluminium aussi dans une base forte, qui dissout son oxyde. Seuils
/// choisis : entre les deux, la réaction est permise mais trop lente pour être vue.
fn attacks(metal: Compound, ph: f64) -> bool {
    let always = ATTACKED[..4].iter().any(|[_, m]| *m == metal);
    always || ph < 4.0 || (metal == Compound::aluminium() && ph > 12.0)
}

/// Le composé défait en ions de [`BASES`], en eau et en H⁺, sans échange d'électrons : le
/// bilan des charges ne tombe juste que si les nombres d'oxydation sont gardés.
fn split(compound: Compound) -> Option<Change> {
    let plain = |e: &Element| !matches!(e, Element::Hydrogen | Element::Oxygen);
    let own: Vec<Element> = compound.elements().filter(plain).collect();
    let bases: Vec<Compound> = (BASES.into_iter())
        .filter(|b| b.elements().filter(plain).all(|e| own.contains(&e)))
        .filter(|b| b.elements().any(|e| plain(&e)))
        .collect();
    let balanced = |parts: [(Compound, u32); 2]| {
        let held =
            |e: Element| -> f64 { (parts.iter()).map(|(c, n)| f64::from(n * c.atoms(e))).sum() };
        if own
            .iter()
            .any(|e| held(*e) != f64::from(compound.atoms(*e)))
        {
            return None;
        }
        let water = f64::from(compound.atoms(Element::Oxygen)) - held(Element::Oxygen);
        let protons =
            f64::from(compound.atoms(Element::Hydrogen)) - held(Element::Hydrogen) - 2.0 * water;
        let charge: f64 = (parts.iter())
            .map(|(c, n)| f64::from(*n) * f64::from(c.charge()))
            .sum();
        if charge + protons != f64::from(compound.charge()) {
            return None;
        }
        let mut terms = vec![(compound, -1.0)];
        for (part, n) in parts {
            add(&mut terms, part, f64::from(n));
        }
        add(&mut terms, Compound::water(), water);
        add(&mut terms, Compound::proton(), protons);
        (terms.len() > 1).then(|| Change::from_terms(terms))
    };
    if own.is_empty() {
        let nothing = (Compound::water(), 0);
        return balanced([nothing, nothing]);
    }
    for (rank, first) in bases.iter().enumerate() {
        for second in &bases[rank..] {
            for a in 1..=6 {
                for b in 0..=6 {
                    if let Some(change) = balanced([(*first, a), (*second, b)]) {
                        return Some(change);
                    }
                }
            }
        }
    }
    None
}

/// Toutes les réactions sans échange d'électrons entre les composés connus, trouvées une
/// fois.
fn known() -> &'static [Change] {
    static KNOWN: OnceLock<Vec<Change>> = OnceLock::new();
    KNOWN.get_or_init(|| {
        (Compound::ALL.iter())
            .filter(|c| !BASES.contains(c) && !ELECTRODES.contains(c))
            .filter_map(|c| split(*c))
            .collect()
    })
}

/// Eau où l'on a mis des composés. L'eau est en excès, les gaz restent au-dessus sous 1 bar,
/// et la température est tenue. Dit où vont les réactions, pas à quelle vitesse.
#[derive(Debug, Clone)]
pub struct Solution {
    volume: f64,
    temperature: f64,
    amounts: Vec<(Compound, f64)>,
    extra: Vec<Change>,
    /// Les couples rapides échangent leurs électrons.
    exchanging: bool,
    /// Dihydrogène parti (mol).
    escaped: f64,
    heat: f64,
}

impl Solution {
    /// `volume` d'eau pure, en m³, à `temperature` (K).
    pub fn new(volume: f64, temperature: f64) -> Result<Self, ChemistryError> {
        if ![volume, temperature]
            .iter()
            .all(|x| x.is_finite() && *x > 0.0)
        {
            return Err(ChemistryError::InvalidInput(
                "volume et température strictement positifs",
            ));
        }
        let mut water = Self {
            volume,
            temperature,
            amounts: Vec::new(),
            extra: Vec::new(),
            exchanging: false,
            escaped: 0.0,
            heat: 0.0,
        };
        water.settle()?;
        water.heat = 0.0;
        Ok(water)
    }

    /// Permet une réaction de plus, une oxydoréduction par exemple.
    pub fn with_change(mut self, change: Change) -> Self {
        self.extra.push(change);
        self
    }

    /// Permet aux couples rapides d'échanger leurs électrons : métaux dans un acide ou dans
    /// un sel d'un autre métal, permanganate, iode, eau de Javel.
    pub fn exchanging_electrons(mut self) -> Self {
        self.exchanging = true;
        self
    }

    /// Ajoute `moles` de chaque composé, puis laisse les réactions se faire. En cas d'erreur,
    /// rien n'est ajouté.
    pub fn pour(&mut self, added: &[(Compound, f64)]) -> Result<(), ChemistryError> {
        if added.iter().any(|(_, n)| !(n.is_finite() && *n >= 0.0)) {
            return Err(ChemistryError::InvalidInput("moles positives"));
        }
        let before = self.clone();
        for (compound, n) in added {
            *self.entry(*compound) += n;
        }
        let mut result = self.settle();
        if self.exchanging && result.is_ok() {
            result = self.bubble();
        }
        if result.is_err() {
            *self = before;
        }
        result
    }

    /// Laisse l'eau attaquer les métaux, tant que son pH le permet. Le dihydrogène s'en va.
    fn bubble(&mut self) -> Result<(), ChemistryError> {
        let hydrogen = Couple::new(Compound::proton(), Compound::hydrogen())?;
        for [ion, metal] in ATTACKED {
            let left = self.amount(metal);
            let couple = Couple::new(ion, metal)?;
            // Un ion absent compte pour un millionième de mole par litre.
            let held = |c: &Compound| self.concentration(*c).max(1e-6);
            let drive = hydrogen
                .potential(self.temperature, |_| self.concentration(Compound::proton()))
                - couple.potential(self.temperature, held);
            if left <= 1e-12 || drive <= 0.0 || !attacks(metal, self.ph()) {
                continue;
            }
            let change = Redox::new(&hydrogen, &couple)?.in_base().change();
            let own = -(change.terms().iter())
                .find(|(c, _)| *c == metal)
                .map_or(-1.0, |(_, n)| *n);
            let after = |extent: f64| {
                let mut next = self.clone();
                for (compound, rate) in change.terms() {
                    if compound.phase() != Phase::Liquid {
                        let place = next.entry(*compound);
                        *place = (*place + rate * extent).max(0.0);
                    }
                }
                next.heat += change.heat() * extent;
                next.settle()?;
                next.escaped += std::mem::take(next.entry(Compound::hydrogen()));
                Ok(next)
            };
            let (mut low, mut high) = (0.0, left / own);
            let mut reached = after(high)?;
            if !attacks(metal, reached.ph()) {
                // L'eau devient trop peu acide avant la fin du métal.
                for _ in 0..40 {
                    let middle = 0.5 * (low + high);
                    reached = after(middle)?;
                    if attacks(metal, reached.ph()) {
                        low = middle;
                    } else {
                        high = middle;
                    }
                }
            }
            *self = reached;
        }
        Ok(())
    }

    fn entry(&mut self, compound: Compound) -> &mut f64 {
        let place = self.amounts.iter().position(|(c, _)| *c == compound);
        let place = place.unwrap_or_else(|| {
            self.amounts.push((compound, 0.0));
            self.amounts.len() - 1
        });
        &mut self.amounts[place].1
    }

    /// Réactions possibles avec les éléments présents.
    fn changes(&self) -> Vec<Change> {
        let present = |e: Element| {
            matches!(e, Element::Hydrogen | Element::Oxygen)
                || (self.amounts.iter()).any(|(c, n)| *n > 0.0 && c.atoms(e) > 0)
        };
        // Les couples présents, chacun face au premier.
        let couples: Vec<Couple> = (COUPLES.iter())
            .filter(|pair| self.exchanging && pair[0].elements().all(present))
            .filter_map(|[high, low]| Couple::new(*high, *low).ok())
            .collect();
        let exchanges = (couples.iter().skip(1))
            .filter_map(|couple| Some(Redox::new(couple, &couples[0]).ok()?.change()));
        (known().iter().cloned().chain(exchanges))
            .filter(|change| (change.terms().iter()).all(|(c, _)| c.elements().all(present)))
            .filter(|change| {
                (change.terms().iter()).all(|(c, _)| !AGED.contains(c) || self.amount(*c) > 0.0)
            })
            .chain(self.extra.iter().cloned())
            .collect()
    }

    /// Fait avancer chaque réaction, l'une après l'autre, jusqu'à son équilibre. Chaque
    /// passage abaisse l'enthalpie libre, qui n'a qu'un minimum.
    fn settle(&mut self) -> Result<(), ChemistryError> {
        let changes = self.changes();
        for change in &changes {
            for (compound, _) in change.terms() {
                if compound.phase() != Phase::Liquid {
                    self.entry(*compound);
                }
            }
        }
        // Telles quelles d'abord : combinées, elles ne savent pas former deux absents à la fois.
        let mut plain = true;
        for _ in 0..SWEEPS {
            let mut moved: f64 = 0.0;
            if plain {
                for change in &changes {
                    moved = moved.max(self.react(change));
                }
            } else {
                for change in self.rewritten(&changes) {
                    moved = moved.max(self.react(&change));
                }
            }
            if moved < 1e-10 && plain {
                return Ok(());
            }
            plain = moved < 1e-10;
        }
        Err(ChemistryError::NotFound)
    }

    /// Les mêmes réactions, combinées pour que chacune forme un seul des corps les plus rares
    /// à partir des plus abondants (méthode VCS de Smith et Missen). Sans cela, elles se
    /// gênent par leurs corps en trace et l'équilibre n'est jamais atteint.
    fn rewritten(&self, changes: &[Change]) -> Vec<Change> {
        let mut order: Vec<(Compound, f64)> = self.amounts.clone();
        order.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut left: Vec<Vec<(Compound, f64)>> =
            changes.iter().map(|c| c.terms().to_vec()).collect();
        let mut done: Vec<Vec<(Compound, f64)>> = Vec::new();
        let rate = |row: &[(Compound, f64)], compound: Compound| {
            (row.iter())
                .find(|(c, _)| *c == compound)
                .map_or(0.0, |(_, n)| *n)
        };
        for (rare, _) in order {
            let Some(place) = left.iter().position(|row| rate(row, rare) != 0.0) else {
                continue;
            };
            let mut pivot = left.swap_remove(place);
            let own = rate(&pivot, rare);
            pivot.iter_mut().for_each(|(_, n)| *n /= own);
            for row in left.iter_mut().chain(&mut done) {
                let by = rate(row, rare);
                if by != 0.0 {
                    pivot.iter().for_each(|(c, n)| add(row, *c, -by * n));
                    // Restes d'arrondi.
                    row.retain(|(c, n)| *c != rare && n.abs() > 1e-9);
                }
            }
            done.push(pivot);
        }
        done.into_iter().map(Change::from_terms).collect()
    }

    /// Porte une réaction à son équilibre ; rend le plus grand changement relatif d'un corps
    /// dissous, ou d'un solide rapporté à tout ce qui est là.
    fn react(&mut self, change: &Change) -> f64 {
        // Rang, moles et coefficient de ce qui peut manquer.
        let terms: Vec<(usize, f64, f64, Phase)> = (change.terms().iter())
            .filter(|(c, _)| c.phase() != Phase::Liquid)
            .map(|(c, rate)| {
                let place = (self.amounts.iter().position(|(a, _)| a == c)).unwrap_or(0);
                (place, self.amounts[place].1, *rate, c.phase())
            })
            .collect();
        let limit = |sign: f64| {
            (terms.iter())
                .filter(|(_, _, rate, _)| rate * sign < 0.0)
                .map(|(_, n, rate, _)| n / rate.abs())
                .fold(f64::INFINITY, f64::min)
        };
        // Une réaction qui ne consomme que de l'eau s'arrête à l'eau présente.
        let bounded = |x: f64| {
            if x.is_finite() {
                x
            } else {
                WATER * self.volume
            }
        };
        let (low, high) = (-bounded(limit(-1.0)), bounded(limit(1.0)));
        let half = 0.5 * (high - low);
        if !(half.is_finite() && half > 0.0) {
            return 0.0;
        }
        // Moles à la distance `gap` de l'une des extrémités.
        let amount = |&(_, n, rate, _): &(usize, f64, f64, Phase), top: bool, gap: f64| {
            let shift = rate * if top { high } else { low };
            let end = n + shift;
            let end = if end > 1e-14 * n.max(shift.abs()) {
                end
            } else {
                0.0
            };
            end + if top { -rate * gap } else { rate * gap }
        };
        let litres = 1e3 * self.volume;
        let constant = change.ln_equilibrium_constant(self.temperature);
        // Positif si la réaction avance encore.
        let drive = |top: bool, gap: f64| {
            let quotient: f64 = (terms.iter())
                .filter(|(.., phase)| *phase == Phase::Dissolved)
                .map(|t| t.2 * (amount(t, top, gap) / litres).ln())
                .sum();
            constant - quotient
        };
        let top = drive(true, half) > 0.0;
        let nearer = |gap: f64| (drive(top, gap) > 0.0) == top;
        let (mut near, mut far) = ((LEAST * half).ln(), half.ln());
        let gap = if nearer(near.exp()) {
            0.0
        } else {
            for _ in 0..80 {
                let between = 0.5 * (near + far);
                if nearer(between.exp()) {
                    far = between;
                } else {
                    near = between;
                }
            }
            (0.5 * (near + far)).exp()
        };
        let all: f64 = terms.iter().map(|t| t.1).sum();
        let mut moved: f64 = 0.0;
        for term in &terms {
            let next = amount(term, top, gap).max(0.0);
            let scale = if term.3 == Phase::Dissolved {
                next.max(term.1)
            } else {
                all
            };
            // Sous quelques milliers de molécules, l'arrondi suffit à faire varier un corps.
            if next.max(term.1) > TRACE {
                moved = moved.max((next - term.1).abs() / scale);
            }
            self.amounts[term.0].1 = next;
        }
        let extent = if top { high - gap } else { low + gap };
        self.heat += change.heat() * extent;
        moved
    }

    /// Moles d'un composé.
    pub fn amount(&self, compound: Compound) -> f64 {
        let gone = if compound == Compound::hydrogen() {
            self.escaped
        } else {
            0.0
        };
        (self.amounts.iter())
            .find(|(c, _)| *c == compound)
            .map_or(gone, |(_, n)| *n + gone)
    }

    /// Composés présents et leurs moles, sans l'eau.
    pub fn contents(&self) -> impl Iterator<Item = (Compound, f64)> {
        (self.amounts.iter())
            .filter(|(c, n)| *n > 0.0 && c.phase() != Phase::Liquid)
            .map(|(c, _)| (*c, self.amount(*c)))
    }

    /// Concentration d'un corps dissous, en mol/L.
    pub fn concentration(&self, compound: Compound) -> f64 {
        self.amount(compound) / (1e3 * self.volume)
    }

    /// pH.
    pub fn ph(&self) -> f64 {
        -self.concentration(Compound::proton()).log10()
    }

    /// Chaleur dégagée par les réactions depuis le départ, en J.
    pub fn heat(&self) -> f64 {
        self.heat
    }

    /// Volume, en m³, du gaz au-dessus de l'eau, sous 1 bar.
    pub fn gas_volume(&self) -> f64 {
        let moles: f64 = (self.amounts.iter())
            .filter(|(c, _)| c.phase() == Phase::Gas)
            .fold(self.escaped, |all, (_, n)| all + n);
        moles * GAS_CONSTANT * self.temperature / 1e5
    }
}
