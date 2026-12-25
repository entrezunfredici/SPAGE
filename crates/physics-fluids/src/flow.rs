//! État de l'écoulement et avance en temps.

use engine_core::{Compute, DVec3};

use crate::{Boundary, FluidError, Grid, poisson::Poisson};

/// Fluide newtonien de masse volumique constante.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fluid {
    density: f64,
    viscosity: f64,
}

impl Fluid {
    /// Masse volumique (kg/m³), strictement positive, et viscosité dynamique
    /// (Pa·s), positive ou nulle. Sans viscosité, le fluide glisse aux parois.
    pub fn new(density: f64, viscosity: f64) -> Result<Self, FluidError> {
        if !(density.is_finite() && density > 0.0) {
            return Err(FluidError::InvalidInput(
                "masse volumique strictement positive",
            ));
        }
        if !(viscosity >= 0.0 && (viscosity / density).is_finite()) {
            return Err(FluidError::InvalidInput("viscosité positive ou nulle"));
        }
        Ok(Self { density, viscosity })
    }

    /// Masse volumique, en kg/m³.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Viscosité dynamique, en Pa·s.
    pub fn viscosity(&self) -> f64 {
        self.viscosity
    }

    /// Viscosité cinématique, en m²/s.
    pub fn kinematic_viscosity(&self) -> f64 {
        self.viscosity / self.density
    }
}

/// Une valeur par face basse de chaque maille, pour chaque composante.
pub(crate) type Faces = [Vec<f64>; 3];

/// Étages du Runge-Kutta d'ordre 3 de Shu et Osher : poids de l'état de départ,
/// puis de l'étage précédent avancé d'un pas d'Euler.
const STAGES: [[f64; 2]; 3] = [[0.0, 1.0], [0.75, 0.25], [1.0 / 3.0, 2.0 / 3.0]];

/// Écoulement en cours.
#[derive(Debug, Clone)]
pub struct Flow {
    grid: Grid,
    fluid: Fluid,
    acceleration: DVec3,
    poisson: Poisson,
    compute: Compute,
    time: f64,
    velocity: Faces,
    /// Tampons d'un pas : étage courant, sa dérivée, potentiel, transformées.
    stage: Faces,
    rate: Faces,
    potential: Vec<f64>,
    scratch: Vec<f64>,
}

impl Flow {
    /// Écoulement partant de `velocity(x)` (m/s), rendu à divergence nulle par
    /// projection. `acceleration` (m/s²) est une force de volume uniforme par
    /// unité de masse : la pesanteur, ou le gradient de pression moteur d'une
    /// conduite périodique.
    pub fn new(
        grid: Grid,
        fluid: Fluid,
        acceleration: DVec3,
        velocity: impl Fn(DVec3) -> DVec3,
    ) -> Result<Self, FluidError> {
        if !acceleration.is_finite() {
            return Err(FluidError::InvalidInput("force de volume finie"));
        }
        let n = grid.len();
        let velocity: Faces = std::array::from_fn(|axis| {
            (0..n)
                .map(|i| {
                    if grid.is_wall_face(axis, grid.coordinates(i)[axis]) {
                        0.0
                    } else {
                        velocity(grid.face_center(axis, i))[axis]
                    }
                })
                .collect()
        });
        if velocity.iter().flatten().any(|u| !u.is_finite()) {
            return Err(FluidError::InvalidInput("vitesse initiale finie"));
        }
        let empty = || std::array::from_fn(|_| vec![0.0; n]);
        let mut flow = Self {
            grid,
            fluid,
            acceleration,
            poisson: Poisson::new(grid),
            compute: Compute::new(),
            time: 0.0,
            stage: velocity,
            velocity: empty(),
            rate: empty(),
            potential: vec![0.0; n],
            scratch: vec![0.0; n],
        };
        flow.project();
        if !flow.stage_is_finite() {
            return Err(FluidError::Diverged);
        }
        std::mem::swap(&mut flow.velocity, &mut flow.stage);
        Ok(flow)
    }

    /// Politique de calcul parallèle ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Plus grand pas accepté pour l'état courant (s), infini pour un fluide au
    /// repos sans viscosité. Il change avec la vitesse ; la condition porte sur
    /// les équations linéarisées, la stabilité non linéaire n'est pas démontrée.
    pub fn max_time_step(&self) -> f64 {
        let (mut advection, mut diffusion) = (0.0, 0.0);
        for axis in (0..3).filter(|&a| !self.grid.is_invariant(a)) {
            let h = self.grid.spacing[axis];
            // Les parois comptent : le fluide approche leur vitesse sans que
            // l'état initial la montre.
            let walls = self.grid.boundaries.iter().map(|b| match b {
                Boundary::Periodic => 0.0,
                Boundary::Walls { low, high } => low[axis].abs().max(high[axis].abs()),
            });
            let fastest = self.velocity[axis]
                .iter()
                .map(|u| u.abs())
                .chain(walls)
                .fold(0.0, f64::max);
            advection += fastest / h;
            diffusion += 4.0 * self.fluid.kinematic_viscosity() / (h * h);
        }
        // Le demi-disque gauche de rayon √3 est dans la région de stabilité.
        3f64.sqrt() / f64::hypot(advection, diffusion)
    }

    /// Avance de `time_step` (s). En cas d'erreur, l'état est inchangé.
    pub fn step(&mut self, time_step: f64) -> Result<(), FluidError> {
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(FluidError::InvalidInput("pas strictement positif"));
        }
        let limit = self.max_time_step();
        if time_step > limit {
            return Err(FluidError::UnstableTimeStep { time_step, limit });
        }
        self.stage.clone_from(&self.velocity);
        for [start, previous] in STAGES {
            self.compute_rate();
            for axis in 0..3 {
                let (u, rate) = (&self.velocity[axis], &self.rate[axis]);
                self.compute.for_each_mut(&mut self.stage[axis], |i, w| {
                    *w = start * u[i] + previous * (*w + time_step * rate[i]);
                });
            }
            self.project();
        }
        if !self.stage_is_finite() {
            return Err(FluidError::Diverged);
        }
        std::mem::swap(&mut self.velocity, &mut self.stage);
        self.time += time_step;
        Ok(())
    }

    /// La grille.
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// Le fluide.
    pub fn fluid(&self) -> Fluid {
        self.fluid
    }

    /// Temps simulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Composante `axis` de la vitesse (m/s), à la face basse de chaque maille
    /// ([`Grid::face_center`]).
    pub fn velocity(&self, axis: usize) -> &[f64] {
        &self.velocity[axis]
    }

    /// Pression (Pa) au centre des mailles, à une constante près : sa moyenne est
    /// nulle. Elle équilibre aussi la force de volume (pression hydrostatique).
    /// Calculée à la demande : une évaluation des forces et une résolution.
    pub fn pressure(&self) -> Vec<f64> {
        let rate: Faces = std::array::from_fn(|axis| {
            self.compute
                .map(self.grid.len(), |i| self.face_rate(&self.velocity, axis, i))
        });
        let mut pressure = self
            .compute
            .map(self.grid.len(), |i| divergence(&self.grid, &rate, i));
        let mut scratch = vec![0.0; pressure.len()];
        self.poisson
            .solve(&self.compute, &mut pressure, &mut scratch);
        for p in &mut pressure {
            *p *= self.fluid.density;
        }
        pressure
    }

    /// Énergie cinétique, en J.
    pub fn kinetic_energy(&self) -> f64 {
        let mass = self.fluid.density * self.grid.cell_volume();
        0.5 * mass
            * self.compute.sum(self.grid.len(), |i| {
                self.velocity.iter().map(|u| u[i] * u[i]).sum()
            })
    }

    /// Plus grande divergence de la vitesse sur une maille, en 1/s : nulle aux
    /// arrondis près.
    pub fn max_divergence(&self) -> f64 {
        (0..self.grid.len())
            .map(|i| divergence(&self.grid, &self.velocity, i).abs())
            .fold(0.0, f64::max)
    }

    fn stage_is_finite(&self) -> bool {
        self.stage.iter().flatten().all(|u| u.is_finite())
    }

    /// Dérivée de l'étage courant, sans la pression.
    fn compute_rate(&mut self) {
        let mut rate = std::mem::take(&mut self.rate);
        for (axis, values) in rate.iter_mut().enumerate() {
            self.compute
                .for_each_mut(values, |i, r| *r = self.face_rate(&self.stage, axis, i));
        }
        self.rate = rate;
    }

    /// Retire à l'étage courant le gradient qui porte sa divergence.
    fn project(&mut self) {
        let (grid, stage) = (&self.grid, &mut self.stage);
        self.compute
            .for_each_mut(&mut self.potential, |i, d| *d = divergence(grid, stage, i));
        self.poisson
            .solve(&self.compute, &mut self.potential, &mut self.scratch);
        let potential = &self.potential;
        for (axis, u) in stage.iter_mut().enumerate() {
            if grid.is_invariant(axis) {
                continue;
            }
            let h = grid.spacing[axis];
            self.compute.for_each_mut(u, |i, u| {
                if let Some(j) = grid.previous(i, axis, grid.coordinates(i)[axis]) {
                    *u -= (potential[i] - potential[j]) / h;
                }
            });
        }
    }

    /// `−∇·(u u) + ν ∇²u + g` pour la composante `a`, à la face basse de la
    /// maille `i` ; 0 sur une paroi.
    fn face_rate(&self, velocity: &Faces, a: usize, i: usize) -> f64 {
        let grid = &self.grid;
        let at = grid.coordinates(i);
        let Some(behind) = grid.previous(i, a, at[a]) else {
            return 0.0;
        };
        let nu = self.fluid.kinematic_viscosity();
        let u = &velocity[a];
        let here = u[i];
        let mut rate = self.acceleration[a];
        for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
            let h = grid.spacing[b];
            let (next, previous) = (grid.next(i, b, at[b]), grid.previous(i, b, at[b]));
            // Vitesse de part et d'autre, puis flux de quantité de mouvement.
            let (after, before, outgoing, incoming);
            if a == b {
                // Au-delà de la dernière maille, la face est la paroi : vitesse nulle.
                after = next.map_or(0.0, |j| u[j]);
                before = u[behind];
                outgoing = 0.25 * (here + after) * (here + after);
                incoming = 0.25 * (here + before) * (here + before);
            } else {
                let carrier = &velocity[b];
                // Adhérence : la valeur fictive derrière la paroi place la
                // vitesse de la paroi à mi-distance. Rien ne la traverse.
                let (low, high) = match grid.boundaries[b] {
                    Boundary::Periodic => (0.0, 0.0),
                    Boundary::Walls { low, high } => (low[a], high[a]),
                };
                (after, outgoing) = match next {
                    Some(j) => {
                        // Maille en diagonale : une maille en arrière sur `a`.
                        let diagonal = j + behind - i;
                        let through = 0.5 * (carrier[j] + carrier[diagonal]);
                        (u[j], through * 0.5 * (here + u[j]))
                    }
                    None => (2.0 * high - here, 0.0),
                };
                (before, incoming) = match previous {
                    Some(j) => {
                        let through = 0.5 * (carrier[i] + carrier[behind]);
                        (u[j], through * 0.5 * (here + u[j]))
                    }
                    None => (2.0 * low - here, 0.0),
                };
            }
            rate += nu * (after - 2.0 * here + before) / (h * h) - (outgoing - incoming) / h;
        }
        rate
    }
}

/// Divergence d'un champ de faces sur une maille ; rien ne traverse les parois.
pub(crate) fn divergence(grid: &Grid, faces: &Faces, i: usize) -> f64 {
    let at = grid.coordinates(i);
    (0..3)
        .filter(|&a| !grid.is_invariant(a))
        .map(|a| {
            let out = grid.next(i, a, at[a]).map_or(0.0, |j| faces[a][j]);
            (out - faces[a][i]) / grid.spacing[a]
        })
        .sum()
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_stability_half_disc_is_inside_the_runge_kutta_region() {
        // |1 + z + z²/2 + z³/6| ≤ 1 pour |z| ≤ √3 et Re z ≤ 0.
        for r in 0..=200 {
            for t in 0..=2000 {
                let radius = 3f64.sqrt() * r as f64 / 200.0;
                let angle = std::f64::consts::PI * (0.5 + t as f64 / 2000.0);
                let (x, y) = (radius * angle.cos(), radius * angle.sin());
                // Horner : 1 + z (1 + z/2 (1 + z/3)).
                let mut p = (1.0, 0.0);
                for k in [3.0, 2.0, 1.0] {
                    p = (1.0 + (x * p.0 - y * p.1) / k, (x * p.1 + y * p.0) / k);
                }
                assert!(f64::hypot(p.0, p.1) <= 1.0 + 1e-12, "z = {x} + {y} i");
            }
        }
    }
}
