//! État de l'onde et avance en temps (saute-mouton).

use engine_core::{Compute, DVec3};

use crate::{Domain, WaveError};

/// Source ponctuelle active pendant un pas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Source {
    /// Indice du nœud ([`crate::Grid::index`]).
    pub node: usize,
    /// Intégrale de `s` sur l'espace, à l'instant du début du pas. En 3D dans un
    /// milieu infini, elle rayonne `strength(t − r/c) / (4 π b r)`.
    pub strength: f64,
}

/// Onde en cours de propagation, à pas de temps fixe.
#[derive(Debug, Clone)]
pub struct WaveField {
    domain: Domain,
    compute: Compute,
    time_step: f64,
    steps: u64,
    /// `u` à l'instant courant et un pas plus tôt.
    current: Vec<f64>,
    previous: Vec<f64>,
}

impl WaveField {
    /// Onde partant de `u = value(x)` et `∂u/∂t = rate(x)`. Les nœuds tenus
    /// ([`crate::Edge::Fixed`]) partent de zéro quoi qu'il arrive. `time_step`
    /// (s) ne doit pas dépasser [`Domain::max_time_step`].
    pub fn new(
        domain: Domain,
        time_step: f64,
        value: impl Fn(DVec3) -> f64,
        rate: impl Fn(DVec3) -> f64,
    ) -> Result<Self, WaveError> {
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(WaveError::InvalidInput("pas strictement positif"));
        }
        let limit = domain.max_time_step();
        if time_step > limit {
            return Err(WaveError::UnstableTimeStep { time_step, limit });
        }
        let sample = |f: &dyn Fn(DVec3) -> f64| -> Vec<f64> {
            (0..domain.grid().len())
                .map(|i| {
                    if domain.is_fixed(i) {
                        0.0
                    } else {
                        f(domain.grid().position(i))
                    }
                })
                .collect()
        };
        let (current, rates) = (sample(&value), sample(&rate));
        if current.iter().chain(&rates).any(|x| !x.is_finite()) {
            return Err(WaveError::InvalidInput("état initial fini"));
        }
        // Développement à l'ordre 2 : la vitesse centrée en 0 vaut exactement `rate`.
        let previous = (0..current.len())
            .map(|i| {
                let acceleration = domain.acceleration(&current, i) - domain.damping(i) * rates[i];
                current[i] - time_step * rates[i] + 0.5 * time_step * time_step * acceleration
            })
            .collect();
        Ok(Self {
            domain,
            compute: Compute::new(),
            time_step,
            steps: 0,
            current,
            previous,
        })
    }

    /// Politique de calcul parallèle ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Avance d'un pas. En cas d'erreur, l'état est inchangé.
    pub fn step(&mut self, sources: &[Source]) -> Result<(), WaveError> {
        for source in sources {
            if source.node >= self.current.len() || self.domain.is_fixed(source.node) {
                return Err(WaveError::InvalidInput("source sur un nœud libre"));
            }
            if !source.strength.is_finite() {
                return Err(WaveError::InvalidInput("source finie"));
            }
        }
        let (domain, u, dt) = (&self.domain, &self.current, self.time_step);
        // Amortissement centré, donc implicite mais local : pas de système à résoudre.
        self.compute
            .for_each_mut(&mut self.previous, |i, previous| {
                let half = 0.5 * dt * domain.damping(i);
                *previous = (2.0 * u[i] - (1.0 - half) * *previous
                    + dt * dt * domain.acceleration(u, i))
                    / (1.0 + half);
            });
        for source in sources {
            let i = source.node;
            let mass = domain.inertia(i) * domain.grid().volume(i);
            self.previous[i] +=
                dt * dt * source.strength / (mass * (1.0 + 0.5 * dt * domain.damping(i)));
        }
        std::mem::swap(&mut self.current, &mut self.previous);
        self.steps += 1;
        Ok(())
    }

    /// Le domaine.
    pub fn domain(&self) -> &Domain {
        &self.domain
    }

    /// Temps simulé, en s.
    pub fn time(&self) -> f64 {
        self.steps as f64 * self.time_step
    }

    /// Valeurs de `u` à l'instant courant, rangées par indice de nœud.
    pub fn values(&self) -> &[f64] {
        &self.current
    }

    /// `½ ∫ (a (∂u/∂t)² + b |∇u|²)`, un demi-pas avant l'instant courant, sous
    /// la forme que le schéma conserve exactement sans amortissement, source ni
    /// bord absorbant.
    ///
    /// C'est l'énergie mécanique (J) quand `u` est un déplacement (corde) ; pour
    /// une pression, une élévation ou un champ électrique, c'est un invariant
    /// utile à la vérification, pas l'énergie physique.
    pub fn invariant(&self) -> f64 {
        let (domain, dt) = (&self.domain, self.time_step);
        0.5 * self.compute.sum(self.current.len(), |i| {
            let rate = (self.current[i] - self.previous[i]) / dt;
            domain.inertia(i) * domain.grid().volume(i) * rate * rate
                + domain.link_product(&self.current, &self.previous, i)
        })
    }
}
