//! Pile : deux demi-piles, un pont salin et un circuit. Le même objet se recharge ou sert
//! d'électrolyseur quand le circuit impose une tension plus grande que la sienne.

use crate::{ChemistryError, Compound, Couple, FARADAY, GAS_CONSTANT, Phase};

/// Litres dans un mètre cube.
const LITRES: f64 = 1e3;
/// Erreur admise sur la charge d'un pas, en part de la charge totale possible.
const TOLERANCE: f64 = 1e-8;
/// Plus petite distance à l'épuisement d'un ion, en part de la charge possible.
const LEAST: f64 = 1e-290;

/// Un compartiment : son couple, son volume et ce qu'il contient.
#[derive(Debug, Clone, PartialEq)]
pub struct Half {
    couple: Couple,
    volume: f64,
    amounts: Vec<(Compound, f64)>,
}

impl Half {
    /// `volume` d'eau en m³ ; `amounts` : moles de chaque solide et de chaque composé dissous
    /// du couple. L'eau et les gaz ne manquent jamais. Un composé dissous ne peut pas être
    /// absent : sa présence, même infime, fixe le potentiel.
    pub fn new(
        couple: Couple,
        volume: f64,
        amounts: &[(Compound, f64)],
    ) -> Result<Self, ChemistryError> {
        if !(volume.is_finite() && volume > 0.0) {
            return Err(ChemistryError::InvalidInput("volume strictement positif"));
        }
        let mut kept = Vec::new();
        for (compound, _) in couple.terms() {
            if matches!(compound.phase(), Phase::Liquid | Phase::Gas) {
                continue;
            }
            let found = amounts.iter().find(|(c, _)| c == compound).map(|(_, n)| *n);
            match found {
                Some(n) if n.is_finite() && n > 0.0 => kept.push((*compound, n)),
                Some(0.0) if compound.phase() == Phase::Solid => kept.push((*compound, 0.0)),
                _ => {
                    return Err(ChemistryError::InvalidInput(
                        "moles de chaque solide et de chaque composé dissous du couple",
                    ));
                }
            }
        }
        if (amounts.iter()).any(|(c, _)| kept.iter().all(|(k, _)| k != c)) {
            return Err(ChemistryError::InvalidInput("composés du couple seulement"));
        }
        Ok(Self {
            couple,
            volume,
            amounts: kept,
        })
    }
}

/// Borne d'une pile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pole {
    /// Là où arrivent les électrons quand la pile débite : réduction.
    Positive,
    /// Là d'où ils partent : oxydation.
    Negative,
}

/// Ce qui relie les deux bornes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Circuit {
    /// Rien.
    Open,
    /// Résistance, en Ω.
    Load(f64),
    /// Générateur qui impose sa tension, en V.
    Source(f64),
}

/// Solide ou composé dissous d'un compartiment.
#[derive(Debug, Clone)]
struct Item {
    compound: Compound,
    pole: Pole,
    volume: f64,
    /// Moles formées par mole d'électrons débitée.
    rate: f64,
    /// Moles à la charge la plus basse, au départ et à la charge la plus haute.
    low: f64,
    start: f64,
    high: f64,
}

/// Charge débitée, repérée depuis l'épuisement le plus proche : près de lui, une
/// concentration de 1e-37 mol/L reste exacte.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Place {
    from_high: bool,
    gap: f64,
}

/// Pile à température tenue. Les concentrations sont uniformes et les réactions des
/// électrodes sans retard : seule la résistance interne limite le courant.
#[derive(Debug, Clone)]
pub struct Cell {
    /// Bornes positive et négative au départ.
    halves: [Half; 2],
    items: Vec<Item>,
    circuit: Circuit,
    resistance: f64,
    temperature: f64,
    standard: f64,
    /// Enthalpie libérée par mole d'électrons, en J.
    enthalpy: f64,
    /// Charges extrêmes, en moles d'électrons.
    ends: [f64; 2],
    /// L'épuisement de chaque extrémité est celui d'un solide.
    solid: [bool; 2],
    place: Place,
    time: f64,
    step: f64,
    work: f64,
}

impl Cell {
    /// `resistance` interne en Ω, `temperature` en K. Le circuit est ouvert.
    pub fn new(
        positive: Half,
        negative: Half,
        resistance: f64,
        temperature: f64,
    ) -> Result<Self, ChemistryError> {
        if ![resistance, temperature]
            .iter()
            .all(|x| x.is_finite() && *x > 0.0)
        {
            return Err(ChemistryError::InvalidInput(
                "résistance interne et température strictement positives",
            ));
        }
        let standard = positive.couple.standard_potential(temperature)
            - negative.couple.standard_potential(temperature);
        let mut enthalpy = 0.0;
        let mut items = Vec::new();
        for (half, pole, sign) in [
            (&positive, Pole::Positive, 1.0),
            (&negative, Pole::Negative, -1.0),
        ] {
            for (compound, n) in half.couple.terms() {
                let rate = sign * n / f64::from(half.couple.electrons());
                enthalpy -= rate * compound.enthalpy();
                if let Some((_, start)) = half.amounts.iter().find(|(c, _)| c == compound) {
                    items.push(Item {
                        compound: *compound,
                        pole,
                        volume: half.volume,
                        rate,
                        low: 0.0,
                        start: *start,
                        high: 0.0,
                    });
                }
            }
        }
        // Le premier composé épuisé dans chaque sens arrête la pile.
        let limit = |sign: f64| {
            (items.iter())
                .filter(|i| i.rate * sign < 0.0)
                .map(|i| (i.start / i.rate.abs(), i.compound.phase() == Phase::Solid))
                .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
                .ok_or(ChemistryError::InvalidInput(
                    "au moins un composé qui s'épuise dans chaque sens",
                ))
        };
        let ((high, high_solid), (low, low_solid)) = (limit(1.0)?, limit(-1.0)?);
        let ends = [-low, high];
        for item in &mut items {
            let at = |x: f64| {
                let n = item.start + item.rate * x;
                if n > 1e-13 * item.start { n } else { 0.0 }
            };
            (item.low, item.high) = (at(ends[0]), at(ends[1]));
        }
        let from_high = high < low;
        Ok(Self {
            halves: [positive, negative],
            items,
            circuit: Circuit::Open,
            resistance,
            temperature,
            standard,
            enthalpy,
            ends,
            solid: [low_solid, high_solid],
            place: Place {
                from_high,
                gap: high.min(low),
            },
            time: 0.0,
            step: f64::INFINITY,
            work: 0.0,
        })
    }

    /// Change ce qui relie les bornes.
    pub fn connect(&mut self, circuit: Circuit) -> Result<(), ChemistryError> {
        let valid = match circuit {
            Circuit::Open => true,
            Circuit::Load(r) => r.is_finite() && r >= 0.0,
            Circuit::Source(u) => u.is_finite(),
        };
        if !valid {
            return Err(ChemistryError::InvalidInput(
                "résistance positive ou tension finie",
            ));
        }
        self.circuit = circuit;
        self.step = f64::INFINITY;
        Ok(())
    }

    fn charge_at(&self, place: Place) -> f64 {
        if place.from_high {
            self.ends[1] - place.gap
        } else {
            self.ends[0] + place.gap
        }
    }

    fn moles(item: &Item, place: Place) -> f64 {
        if place.from_high {
            item.high - item.rate * place.gap
        } else {
            item.low + item.rate * place.gap
        }
    }

    fn dissolved(&self) -> impl Iterator<Item = &Item> {
        (self.items.iter()).filter(|i| i.compound.phase() == Phase::Dissolved)
    }

    fn voltage_at(&self, place: Place) -> f64 {
        let sum: f64 = (self.dissolved())
            .map(|i| i.rate * (Self::moles(i, place) / (i.volume * LITRES)).ln())
            .sum();
        self.standard - GAS_CONSTANT * self.temperature / FARADAY * sum
    }

    fn current_at(&self, place: Place) -> f64 {
        let current = match self.circuit {
            Circuit::Open => 0.0,
            Circuit::Load(r) => self.voltage_at(place) / (self.resistance + r),
            Circuit::Source(u) => (self.voltage_at(place) - u) / self.resistance,
        };
        // Un solide épuisé ne peut plus réagir que dans l'autre sens.
        if place.gap == 0.0 && (current > 0.0) == place.from_high {
            0.0
        } else {
            current
        }
    }

    /// Enthalpie libre, à une constante près, en J.
    fn free_energy(&self, place: Place) -> f64 {
        let mixing: f64 = (self.dissolved())
            .map(|i| {
                let n = Self::moles(i, place);
                n * (n / (i.volume * LITRES)).ln() - n
            })
            .sum();
        GAS_CONSTANT * self.temperature * mixing - FARADAY * self.standard * self.charge_at(place)
    }

    /// État où la charge vaut `base + time · I / F`. Le courant baisse quand la charge monte :
    /// la solution est unique, et la dichotomie la trouve toujours.
    fn implicit(&self, base: f64, time: f64) -> Place {
        let half = 0.5 * (self.ends[1] - self.ends[0]);
        let excess = |place: Place| {
            let left = if place.from_high {
                (self.ends[1] - base) - place.gap
            } else {
                (self.ends[0] - base) + place.gap
            };
            left - time / FARADAY * self.current_at(place)
        };
        let middle = Place {
            from_high: true,
            gap: half,
        };
        let from_high = excess(middle) < 0.0;
        let at = |gap: f64| Place { from_high, gap };
        // Vrai si l'état cherché est encore plus près de l'épuisement.
        let nearer = |gap: f64| (excess(at(gap)) < 0.0) == from_high;
        let least = LEAST * half;
        if nearer(least) {
            let solid = self.solid[usize::from(from_high)];
            return at(if solid { 0.0 } else { least });
        }
        let (mut near, mut far) = (least.ln(), half.ln());
        while far - near > 1e-15 * near.abs().max(1.0) {
            let between = 0.5 * (near + far);
            if between <= near || between >= far {
                break;
            }
            if nearer(between.exp()) {
                far = between;
            } else {
                near = between;
            }
        }
        at((0.5 * (near + far)).exp())
    }

    /// Un pas de Runge-Kutta implicite d'ordre 2, stable quel que soit le pas (Alexander,
    /// 1977).
    fn advanced(&self, from: Place, time: f64) -> Place {
        let share = 1.0 - std::f64::consts::FRAC_1_SQRT_2;
        let start = self.charge_at(from);
        let first = self.charge_at(self.implicit(start, share * time));
        let base = start + (1.0 - share) / share * (first - start);
        self.implicit(base, share * time)
    }

    /// Avance de `duration` (s).
    pub fn advance(&mut self, duration: f64) -> Result<(), ChemistryError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(ChemistryError::InvalidInput("durée strictement positive"));
        }
        let end = self.time + duration;
        let scale = TOLERANCE * (self.ends[1] - self.ends[0]);
        while self.circuit != Circuit::Open && self.time < end {
            let left = end - self.time;
            let time = self.step.min(left);
            let whole = self.charge_at(self.advanced(self.place, time));
            let middle = self.advanced(self.place, 0.5 * time);
            let next = self.advanced(middle, 0.5 * time);
            let error = (self.charge_at(next) - whole).abs();
            let grow = (0.9 * (scale / error.max(1e-300)).cbrt()).clamp(0.2, 4.0);
            if error > scale && time > 1e-12 * duration {
                self.step = time * grow.min(0.8);
                continue;
            }
            let passed = FARADAY * (self.charge_at(next) - self.charge_at(self.place));
            self.work += match self.circuit {
                Circuit::Open => 0.0,
                Circuit::Load(r) => {
                    let released = self.free_energy(self.place) - self.free_energy(next);
                    released * r / (r + self.resistance)
                }
                Circuit::Source(u) => u * passed,
            };
            self.place = next;
            self.time = if time == left { end } else { self.time + time };
            self.step = time * grow;
        }
        self.time = end;
        Ok(())
    }

    /// Temps écoulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Tension à vide, en V (loi de Nernst).
    pub fn voltage(&self) -> f64 {
        self.voltage_at(self.place)
    }

    /// Tension entre les bornes, en V.
    pub fn terminal_voltage(&self) -> f64 {
        self.voltage() - self.resistance * self.current()
    }

    /// Courant débité, en A ; négatif quand le circuit recharge la pile.
    pub fn current(&self) -> f64 {
        self.current_at(self.place)
    }

    /// La même pile, dont une part `lost` de chaque solide ne réagit plus. Temps, travail et
    /// chaleur repartent de zéro ; le circuit est gardé.
    pub fn worn(&self, lost: f64) -> Result<Self, ChemistryError> {
        if !(0.0..1.0).contains(&lost) {
            return Err(ChemistryError::InvalidInput("part perdue entre 0 et 1"));
        }
        let half = |rank: usize, pole: Pole| {
            let half = &self.halves[rank];
            let amounts: Vec<_> = (half.amounts.iter())
                .map(|(c, _)| {
                    let left = if c.phase() == Phase::Solid {
                        1.0 - lost
                    } else {
                        1.0
                    };
                    (*c, left * self.amount(pole, *c))
                })
                .collect();
            Half::new(half.couple.clone(), half.volume, &amounts)
        };
        let mut worn = Self::new(
            half(0, Pole::Positive)?,
            half(1, Pole::Negative)?,
            self.resistance,
            self.temperature,
        )?;
        worn.connect(self.circuit)?;
        Ok(worn)
    }

    /// Charge débitée depuis le départ, en C.
    pub fn charge(&self) -> f64 {
        FARADAY * self.charge_at(self.place)
    }

    /// Charges (C) où un composé s'épuise, en recharge puis en débit.
    pub fn limits(&self) -> [f64; 2] {
        self.ends.map(|x| FARADAY * x)
    }

    /// Moles d'un solide ou d'un composé dissous ; zéro s'il n'est pas dans ce compartiment.
    pub fn amount(&self, pole: Pole, compound: Compound) -> f64 {
        (self.items.iter())
            .find(|i| i.pole == pole && i.compound == compound)
            .map_or(0.0, |i| Self::moles(i, self.place))
    }

    /// Travail électrique donné au circuit depuis le départ, en J ; négatif s'il en a fourni.
    pub fn work(&self) -> f64 {
        self.work
    }

    /// Énergie perdue dans la résistance interne, en J.
    pub fn lost(&self) -> f64 {
        let start = Place {
            from_high: self.ends[1] < -self.ends[0],
            gap: self.ends[1].min(-self.ends[0]),
        };
        self.free_energy(start) - self.free_energy(self.place) - self.work
    }

    /// Chaleur cédée à l'extérieur, en J : l'énergie perdue, et l'entropie des réactions.
    pub fn heat(&self) -> f64 {
        self.enthalpy * self.charge_at(self.place) - self.work
    }
}

/// Part de sa capacité qu'une batterie lithium-fer-phosphate a perdue après avoir débité
/// `cycles` fois sa capacité, à `t` (K). Loi de Wang et al. (2011), ajustée sur des éléments
/// de 2,2 Ah entre 15 et 60 °C, pour un courant d'une décharge en deux heures ; employée ici
/// aussi pour des courants plus faibles.
pub fn phosphate_fade(cycles: f64, t: f64) -> f64 {
    let speed = (-(31_700.0 - 370.3 * 0.5) / (GAS_CONSTANT * t)).exp();
    (316.30 * speed * (2.2 * cycles.max(0.0)).powf(0.55)).min(1.0)
}
