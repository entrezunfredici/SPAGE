//! Cycles d'un gaz parfait.

use crate::{
    Balance, Change, GasState, Path, ThermalError, Thermostats, Transformation, gas::positive,
};

/// Suite de transformations lentes qui ramène le gaz à son départ. Cycle idéal : ni
/// frottement, ni fuite, ni vitesse.
#[derive(Debug, Clone, PartialEq)]
pub struct Cycle {
    changes: Vec<Change>,
    /// La chaleur rendue à volume constant sert à réchauffer le gaz au retour.
    regenerated: bool,
}

impl Cycle {
    /// Carnot : du gaz `start`, à la température du chaud, détente isotherme de `ratio`
    /// fois le volume, détente adiabatique jusqu'à `cold` (K), puis retour de même.
    pub fn carnot(start: GasState, ratio: f64, cold: f64) -> Result<Self, ThermalError> {
        larger(ratio)?;
        let hot = start.temperature();
        let limits = Thermostats::new(hot, cold)?;
        let spread = (limits.hot() / limits.cold()).powf(1.0 / (start.gas().gamma() - 1.0));
        let v = start.volume();
        Self::through(
            start,
            [
                Transformation::Isothermal { volume: v * ratio },
                Transformation::Adiabatic {
                    volume: v * ratio * spread,
                },
                Transformation::Isothermal { volume: v * spread },
                Transformation::Adiabatic { volume: v },
            ],
        )
    }

    /// Otto (moteur à essence) : du gaz froid `start`, compression adiabatique de `ratio`,
    /// chauffage à volume constant jusqu'à `hottest` (K), détente, refroidissement.
    pub fn otto(start: GasState, ratio: f64, hottest: f64) -> Result<Self, ThermalError> {
        larger(ratio)?;
        let v = start.volume();
        let (gamma, t) = (start.gas().gamma(), start.temperature());
        larger(hottest / (t * ratio.powf(gamma - 1.0)))?;
        Self::through(
            start,
            [
                Transformation::Adiabatic { volume: v / ratio },
                Transformation::Isochoric {
                    temperature: hottest,
                },
                Transformation::Adiabatic { volume: v },
                Transformation::Isochoric { temperature: t },
            ],
        )
    }

    /// Diesel : comme Otto, mais le chauffage se fait à pression constante, jusqu'à
    /// `cutoff` fois le volume le plus petit.
    pub fn diesel(start: GasState, ratio: f64, cutoff: f64) -> Result<Self, ThermalError> {
        larger(cutoff)?;
        larger(ratio / cutoff)?;
        let v = start.volume();
        Self::through(
            start,
            [
                Transformation::Adiabatic { volume: v / ratio },
                Transformation::Isobaric {
                    volume: v / ratio * cutoff,
                },
                Transformation::Adiabatic { volume: v },
                Transformation::Isochoric {
                    temperature: start.temperature(),
                },
            ],
        )
    }

    /// Brayton (turbine à gaz) : du gaz froid `start`, compression adiabatique jusqu'à
    /// `ratio` fois la pression, chauffage à pression constante jusqu'à `hottest` (K),
    /// détente, refroidissement à pression constante.
    pub fn brayton(start: GasState, ratio: f64, hottest: f64) -> Result<Self, ThermalError> {
        larger(ratio)?;
        let gamma = start.gas().gamma();
        let small = start.volume() * ratio.powf(-1.0 / gamma);
        let warm = start.temperature() * ratio.powf(1.0 - 1.0 / gamma);
        larger(hottest / warm)?;
        let large = hottest / warm;
        Self::through(
            start,
            [
                Transformation::Adiabatic { volume: small },
                Transformation::Isobaric {
                    volume: small * large,
                },
                Transformation::Adiabatic {
                    volume: start.volume() * large,
                },
                Transformation::Isobaric {
                    volume: start.volume(),
                },
            ],
        )
    }

    /// Stirling : du gaz `start`, à la température du chaud, détente isotherme de `ratio`
    /// fois le volume, refroidissement à volume constant jusqu'à `cold` (K), puis retour
    /// de même. Avec `regenerated`, un régénérateur parfait garde la chaleur rendue pour
    /// réchauffer le gaz.
    pub fn stirling(
        start: GasState,
        ratio: f64,
        cold: f64,
        regenerated: bool,
    ) -> Result<Self, ThermalError> {
        larger(ratio)?;
        let hot = start.temperature();
        Thermostats::new(hot, cold)?;
        let v = start.volume();
        let mut cycle = Self::through(
            start,
            [
                Transformation::Isothermal { volume: v * ratio },
                Transformation::Isochoric { temperature: cold },
                Transformation::Isothermal { volume: v },
                Transformation::Isochoric { temperature: hot },
            ],
        )?;
        cycle.regenerated = regenerated;
        Ok(cycle)
    }

    fn through(start: GasState, steps: [Transformation; 4]) -> Result<Self, ThermalError> {
        let mut state = start;
        let changes = (steps.into_iter())
            .map(|step| {
                let change = state.follow(step)?;
                state = change.end();
                Ok(change)
            })
            .collect::<Result<_, _>>()?;
        Ok(Self {
            changes,
            regenerated: false,
        })
    }

    /// Le cycle à l'envers : un moteur devient réfrigérateur ou pompe à chaleur.
    pub fn reversed(&self) -> Self {
        Self {
            changes: (self.changes.iter().rev())
                .filter_map(Change::reversed)
                .collect(),
            regenerated: self.regenerated,
        }
    }

    /// Les transformations, dans l'ordre.
    pub fn changes(&self) -> &[Change] {
        &self.changes
    }

    /// Chaleur que cette étape échange avec un thermostat, en J. Celle qu'un régénérateur
    /// garde ne compte pas.
    pub fn exchanged(&self, change: &Change) -> f64 {
        if self.regenerated && change.path() == Some(Path::Isochoric) {
            0.0
        } else {
            change.heat()
        }
    }

    /// Travail reçu par tour, en J : négatif pour un moteur.
    pub fn work(&self) -> f64 {
        self.changes.iter().map(Change::work).sum()
    }

    /// Bilan d'un tour. Un moteur reçoit sa chaleur du chaud et rend au froid ; à
    /// l'envers, il la prend au froid.
    pub fn balance(&self) -> Balance {
        let total = |sign: f64| -> f64 {
            (self.changes.iter().map(|c| self.exchanged(c)))
                .filter(|q| q * sign > 0.0)
                .sum()
        };
        let (received, given) = (total(1.0), total(-1.0));
        let work = self.work();
        let [hot, cold] = if work < 0.0 {
            [received, given]
        } else {
            [given, received]
        };
        Balance { hot, cold, work }
    }

    /// Thermostats les plus proches en température qui permettent ce cycle : la chaleur
    /// doit toujours aller du plus chaud au moins chaud. Refusé si le cycle à l'envers ne
    /// peut rien prendre à un corps plus froid que celui qu'il chauffe.
    pub fn thermostats(&self) -> Result<Thermostats, ThermalError> {
        let bounds = |sign: f64| {
            (self.changes.iter())
                .filter(move |c| self.exchanged(c) * sign > 0.0)
                .flat_map(|c| [c.start().temperature(), c.end().temperature()])
        };
        let hottest = bounds(1.0).fold(0.0, f64::max);
        let coldest = bounds(-1.0).fold(f64::INFINITY, f64::min);
        if self.work() < 0.0 {
            Thermostats::new(hottest, coldest)
        } else {
            Thermostats::new(coldest, hottest)
        }
    }
}

/// Un rapport fini et plus grand que 1.
fn larger(ratio: f64) -> Result<(), ThermalError> {
    positive(&[ratio])?;
    if ratio <= 1.0 {
        return Err(ThermalError::InvalidInput(
            "rapport de volume, de pression ou de température plus grand que 1",
        ));
    }
    Ok(())
}
