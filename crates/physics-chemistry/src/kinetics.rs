//! Vitesse des réactions dans une enceinte fermée.

use crate::{ChemistryError, GAS_CONSTANT, Mixture, Reaction, Species, equilibrium::solve};

/// Loi d'Arrhenius : `k = A T^b exp(−E / (R T))`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Arrhenius {
    /// `A`, dans l'unité qui donne une vitesse en mol/(m³·s) avec des mol/m³.
    pub factor: f64,
    /// `b`.
    pub exponent: f64,
    /// Énergie d'activation `E`, en J/mol.
    pub energy: f64,
}

impl Arrhenius {
    /// Constante de vitesse à `t` (K).
    pub fn at(&self, t: f64) -> f64 {
        self.factor * t.powf(self.exponent) * (-self.energy / (GAS_CONSTANT * t)).exp()
    }
}

/// Une réaction en cours : son avancement et sa vitesse.
#[derive(Debug, Clone)]
struct Path {
    /// Moles formées de chaque espèce du mélange, par mole d'avancement.
    changes: Vec<f64>,
    /// Exposant de la concentration de chaque espèce dans la vitesse.
    orders: Vec<f64>,
    law: Arrhenius,
}

/// Enceinte fermée, bien mélangée, de volume constant, où des réactions avancent à sens
/// unique. Les atomes et l'énergie se conservent à l'arrondi près : seuls les avancements sont
/// intégrés (Euler implicite extrapolé, d'ordre 2, à pas adapté).
#[derive(Debug, Clone)]
pub struct Reactor {
    species: Vec<Species>,
    /// En mol/m³.
    concentrations: Vec<f64>,
    temperature: f64,
    /// Énergie interne (J/m³) ; `None` : température tenue.
    energy: Option<f64>,
    paths: Vec<Path>,
    time: f64,
    step: f64,
    tolerance: f64,
}

impl Reactor {
    /// `mixture` à `t` (K) et `p` (Pa), sans échange de chaleur.
    pub fn new(mixture: &Mixture, t: f64, p: f64) -> Result<Self, ChemistryError> {
        if !(t.is_finite() && t > 0.0 && p.is_finite() && p > 0.0) {
            return Err(ChemistryError::InvalidInput(
                "température et pression strictement positives",
            ));
        }
        let density = p / (GAS_CONSTANT * t) / mixture.moles();
        Ok(Self {
            species: mixture.parts.iter().map(|(s, _)| *s).collect(),
            concentrations: mixture.parts.iter().map(|(_, n)| n * density).collect(),
            temperature: t,
            energy: Some(density * mixture.internal_energy(t)),
            paths: Vec::new(),
            time: 0.0,
            step: f64::INFINITY,
            tolerance: 1e-6,
        })
    }

    /// Tient la température, au lieu d'isoler l'enceinte.
    pub fn isothermal(mut self) -> Self {
        self.energy = None;
        self
    }

    /// Ajoute une réaction. `orders` : exposants des concentrations dans sa vitesse ; vide : le
    /// nombre de moles consommées de chaque espèce.
    pub fn with_reaction(
        mut self,
        reaction: &Reaction,
        law: Arrhenius,
        orders: &[(Species, f64)],
    ) -> Result<Self, ChemistryError> {
        if ![law.factor, law.exponent, law.energy]
            .iter()
            .all(|x| x.is_finite())
            || law.factor < 0.0
            || orders.iter().any(|(_, o)| !(o.is_finite() && *o >= 0.0))
        {
            return Err(ChemistryError::InvalidInput(
                "loi finie, facteur et ordres positifs",
            ));
        }
        let consumed: Vec<_> = (reaction.terms().iter())
            .filter(|(_, n)| *n < 0.0)
            .map(|(s, n)| (*s, -n))
            .collect();
        let orders = if orders.is_empty() {
            &consumed[..]
        } else {
            orders
        };
        for (species, _) in reaction.terms().iter().chain(orders) {
            if !self.species.contains(species) {
                self.species.push(*species);
                self.concentrations.push(0.0);
                for path in &mut self.paths {
                    path.changes.push(0.0);
                    path.orders.push(0.0);
                }
            }
        }
        let table = |list: &[(Species, f64)]| -> Vec<f64> {
            (self.species.iter())
                .map(|s| list.iter().filter(|(o, _)| o == s).map(|(_, n)| n).sum())
                .collect()
        };
        let path = Path {
            changes: table(reaction.terms()),
            orders: table(orders),
            law,
        };
        self.paths.push(path);
        Ok(self)
    }

    /// Temps écoulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Température, en K.
    pub fn temperature(&self) -> f64 {
        self.temperature
    }

    /// Pression, en Pa.
    pub fn pressure(&self) -> f64 {
        self.concentrations.iter().sum::<f64>() * GAS_CONSTANT * self.temperature
    }

    /// Concentration d'une espèce, en mol/m³.
    pub fn concentration(&self, species: Species) -> f64 {
        (self.species.iter().zip(&self.concentrations))
            .filter(|(s, _)| **s == species)
            .map(|(_, c)| c)
            .sum()
    }

    /// Concentrations après les avancements `x` (mol/m³).
    fn after(&self, start: &[f64], x: &[f64]) -> Vec<f64> {
        let mut c = start.to_vec();
        for (path, x) in self.paths.iter().zip(x) {
            for (c, change) in c.iter_mut().zip(&path.changes) {
                *c += change * x;
            }
        }
        c
    }

    /// Température (K) qui donne au mélange l'énergie interne de l'enceinte.
    fn heat(&self, c: &[f64], guess: f64) -> Option<f64> {
        let Some(energy) = self.energy else {
            return Some(self.temperature);
        };
        let mut t = guess;
        for _ in 0..60 {
            let (mut u, mut capacity) = (-energy, 0.0);
            for (s, c) in self.species.iter().zip(c) {
                u += c * (s.enthalpy(t) - GAS_CONSTANT * t);
                capacity += c * (s.capacity(t) - GAS_CONSTANT);
            }
            let change = -u / capacity;
            t = (t + change).clamp(0.5 * t, 2.0 * t);
            if change.abs() < 1e-11 * t {
                return Some(t);
            }
        }
        None
    }

    fn rates(&self, c: &[f64], t: f64) -> Vec<f64> {
        (self.paths.iter())
            .map(|path| {
                let product: f64 = (path.orders.iter().zip(c))
                    .filter(|(o, _)| **o > 0.0)
                    .map(|(o, c)| c.max(0.0).powf(*o))
                    .product();
                path.law.at(t) * product
            })
            .collect()
    }

    /// Un pas d'Euler implicite ; rend les concentrations et la température.
    fn implicit(&self, start: &[f64], guess: f64, dt: f64) -> Option<(Vec<f64>, f64)> {
        let m = self.paths.len();
        let scale: f64 = start.iter().sum();
        let mut x = vec![0.0; m];
        let residual = |x: &[f64]| -> Option<Vec<f64>> {
            let c = self.after(start, x);
            let t = self.heat(&c, guess)?;
            let rates = self.rates(&c, t);
            Some(x.iter().zip(rates).map(|(x, r)| x - dt * r).collect())
        };
        for _ in 0..25 {
            let base = residual(&x)?;
            let mut matrix = vec![vec![0.0; m + 1]; m];
            for j in 0..m {
                let nudge = 1e-8 * scale;
                let mut moved = x.clone();
                moved[j] += nudge;
                let next = residual(&moved)?;
                for (row, (a, b)) in matrix.iter_mut().zip(next.iter().zip(&base)) {
                    row[j] = (a - b) / nudge;
                }
            }
            for (row, b) in matrix.iter_mut().zip(&base) {
                row[m] = -b;
            }
            let change = solve(matrix)?;
            let mut moved: f64 = 0.0;
            for (x, d) in x.iter_mut().zip(change) {
                *x += d;
                moved = moved.max(d.abs());
            }
            if !moved.is_finite() {
                return None;
            }
            if moved < 1e-12 * scale {
                let c = self.after(start, &x);
                if c.iter().any(|c| *c < -1e-9 * scale) {
                    return None;
                }
                let t = self.heat(&c, guess)?;
                return Some((c, t));
            }
        }
        None
    }

    /// Avance de `duration` (s). En cas d'erreur, l'état est celui du dernier pas réussi.
    pub fn advance(&mut self, duration: f64) -> Result<(), ChemistryError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(ChemistryError::InvalidInput("durée strictement positive"));
        }
        let end = self.time + duration;
        while self.time < end && !self.paths.is_empty() {
            let left = end - self.time;
            let dt = self.step.min(left);
            if dt < 1e-14 * duration {
                return Err(ChemistryError::NotFound);
            }
            let whole = self.implicit(&self.concentrations, self.temperature, dt);
            let halves = self
                .implicit(&self.concentrations, self.temperature, 0.5 * dt)
                .and_then(|(c, t)| self.implicit(&c, t, 0.5 * dt));
            let (Some((once, _)), Some((twice, t))) = (whole, halves) else {
                self.step = 0.25 * dt;
                continue;
            };
            let scale: f64 = self.concentrations.iter().sum();
            let gap = (once.iter().zip(&twice))
                .map(|(a, b)| (a - b).abs() / scale)
                .fold(0.0, f64::max);
            let grow = (0.8 * (self.tolerance / gap.max(1e-300)).sqrt()).clamp(0.2, 4.0);
            if gap > self.tolerance {
                self.step = dt * grow.min(0.8);
                continue;
            }
            let better: Vec<f64> = (once.iter().zip(&twice))
                .map(|(a, b)| (2.0 * b - a).max(0.0))
                .collect();
            // Une espèce épuisée ne devient pas négative : l'extrapolation est alors refusée.
            let kept = if (once.iter().zip(&twice)).all(|(a, b)| 2.0 * b >= *a) {
                better
            } else {
                twice.iter().map(|c| c.max(0.0)).collect()
            };
            self.temperature = self.heat(&kept, t).ok_or(ChemistryError::NotFound)?;
            self.concentrations = kept;
            self.time = if dt == left { end } else { self.time + dt };
            self.step = dt * grow;
        }
        self.time = end;
        Ok(())
    }
}
