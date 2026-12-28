//! État de l'écoulement et avance en temps.

use engine_core::{Compute, DVec3};

use crate::{
    Body, Boundary, FluidError, Grid, Heat, burn::Burning, gas::Mixed, grid::Links, heat::Warmth,
    poisson::Poisson, subgrid::Subgrid,
};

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
pub(crate) const STAGES: [[f64; 2]; 3] = [[0.0, 1.0], [0.75, 0.25], [1.0 / 3.0, 2.0 / 3.0]];

/// Écoulement en cours.
#[derive(Debug, Clone)]
pub struct Flow {
    pub(crate) grid: Grid,
    pub(crate) links: Links,
    pub(crate) fluid: Fluid,
    pub(crate) acceleration: DVec3,
    pub(crate) poisson: Poisson,
    pub(crate) compute: Compute,
    pub(crate) time: f64,
    pub(crate) velocity: Faces,
    /// Tampons d'un pas : étage courant, sa dérivée, potentiel, transformées.
    pub(crate) stage: Faces,
    pub(crate) rate: Faces,
    potential: Vec<f64>,
    scratch: Vec<f64>,
    pub(crate) warmth: Option<Warmth>,
    pub(crate) subgrid: Option<Subgrid>,
    /// Force par unité de volume (N/m³) aux faces ; vide : aucune.
    pub(crate) blow: Option<Faces>,
    pub(crate) bodies: Vec<Body>,
    /// Ce qui ne sert qu'avec des corps ou un gaz dilatable.
    pub(crate) mixed: Mixed,
    /// Débit qui peut manquer à une maille pendant un pas, en parts de maille.
    pub(crate) volume_error: f64,
    pub(crate) burning: Option<Burning>,
    /// Part du gaz remplacée par de l'air frais, en 1/s ; vide : boîte fermée.
    pub(crate) renewal: Vec<f64>,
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
            links: Links::new(grid),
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
            warmth: None,
            subgrid: None,
            blow: None,
            bodies: Vec::new(),
            mixed: Mixed::default(),
            volume_error: 1e-11,
            burning: None,
            renewal: Vec::new(),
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

    /// Ajoute la température, `temperature(x)` au départ (K). Le fluide plus chaud que
    /// la référence est poussé à l'opposé de l'accélération de volume, `−β (T − T₀) g`
    /// (Boussinesq) : valable tant que `β |T − T₀|` est petit devant 1, soit une
    /// trentaine de degrés dans l'air. Au-delà, [`Heat::as_gas`].
    pub fn with_heat(
        mut self,
        heat: Heat,
        temperature: impl Fn(DVec3) -> f64,
    ) -> Result<Self, FluidError> {
        let start = (0..self.grid.len())
            .map(|i| temperature(self.grid.cell_center(i)))
            .collect();
        self.warmth = Some(Warmth::new(&self.links, heat, self.fluid.density, start)?);
        Ok(self)
    }

    /// Freine l'écoulement comme le font les tourbillons plus petits que la maille
    /// (Smagorinsky), pour un maillage qui ne les montre pas : `constant` vaut environ
    /// 0,17, et `prandtl` est le nombre de Prandtl turbulent. Approximation : sans cet
    /// appel, seules les équations de base sont résolues.
    pub fn with_subgrid(mut self, constant: f64, prandtl: f64) -> Result<Self, FluidError> {
        let mut subgrid = Subgrid::new(&self.links, constant, prandtl)?;
        subgrid.update(&self.compute, &self.links, &self.velocity, self.slips());
        self.subgrid = Some(subgrid);
        Ok(self)
    }

    /// Puissance de chauffe de chaque maille, en W/m³, jusqu'au prochain appel. Refusée
    /// sans température ([`Self::with_heat`]).
    pub fn set_heat_source(&mut self, power: &[f64]) -> Result<(), FluidError> {
        self.warmth
            .as_mut()
            .ok_or(FluidError::InvalidInput("écoulement sans température"))?
            .set_source(power)
    }

    /// Température au centre des mailles, en K.
    pub fn temperature(&self) -> Option<&[f64]> {
        self.warmth.as_ref().map(|w| &w.temperature[..])
    }

    /// Chaleur que les parois basse et haute de l'axe donnent au fluide, en W ; nulle
    /// sans température.
    pub fn wall_heat(&self, axis: usize) -> [f64; 2] {
        self.warmth
            .as_ref()
            .map_or([0.0; 2], |w| w.wall_heat(&self.links, axis))
    }

    /// Vitesse en un point de la boîte (m/s), interpolée entre les faces voisines ; hors
    /// de la boîte, celle du point le plus proche ou de son image périodique.
    pub fn velocity_at(&self, x: DVec3) -> DVec3 {
        let grid = &self.grid;
        let mut place = [0.0; 3];
        for (a, p) in place.iter_mut().enumerate() {
            let length = grid.cells[a] as f64;
            let at = x[a] / grid.spacing[a];
            *p = if grid.is_periodic(a) {
                at.rem_euclid(length)
            } else {
                at.clamp(0.0, length)
            };
        }
        DVec3::from_array(std::array::from_fn(|a| {
            let at: [f64; 3] = std::array::from_fn(|b| place[b] - if a == b { 0.0 } else { 0.5 });
            let first = at.map(f64::floor);
            (0..8)
                .map(|k| {
                    let mut weight = 1.0;
                    let cell = std::array::from_fn(|b| {
                        let part = at[b] - first[b];
                        let up = k >> b & 1;
                        weight *= if up == 1 { part } else { 1.0 - part };
                        first[b] as isize + up
                    });
                    if weight == 0.0 {
                        0.0
                    } else {
                        weight * beyond(grid, &self.velocity, self.slips(), a, cell)
                    }
                })
                .sum()
        }))
    }

    /// Sans viscosité, le fluide glisse aux parois.
    pub(crate) fn slips(&self) -> bool {
        self.fluid.viscosity == 0.0
    }

    /// Plus grand pas accepté pour l'état courant (s), infini pour un fluide au
    /// repos sans viscosité. Il change avec la vitesse ; la condition porte sur
    /// les équations linéarisées, la stabilité non linéaire n'est pas démontrée.
    pub fn max_time_step(&self) -> f64 {
        if self.is_mixed() {
            return self.max_mixed_step();
        }
        let (mut advection, mut sharpness) = (0.0, 0.0);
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
            sharpness += 4.0 / (h * h);
        }
        // Le demi-disque gauche de rayon √3 est dans la région de stabilité.
        let limit = |fast: f64, slow: f64| 3f64.sqrt() / f64::hypot(fast, slow);
        let eddies = self.subgrid.as_ref().map_or(0.0, Subgrid::most);
        // `∇·(2 ν_t S)` freine au plus deux fois plus que `ν_t ∇²u`.
        let friction = sharpness * (self.fluid.kinematic_viscosity() + 2.0 * eddies);
        let Some(warmth) = &self.warmth else {
            return limit(advection, friction);
        };
        // Pulsation des ondes internes, quand le chaud est au-dessus du froid.
        let waves = (self.acceleration.length()
            * warmth.heat.expansion().abs()
            * warmth.steepest(&self.links))
        .sqrt();
        let prandtl = self.subgrid.as_ref().map_or(1.0, |s| s.prandtl);
        let spread = sharpness * (warmth.diffusivity() + eddies / prandtl);
        let coupled = limit(advection + waves, friction.max(spread));
        if warmth.is_bounded() {
            // Chaque étage est une moyenne à poids positifs des mailles voisines.
            coupled.min(1.0 / (2.0 * advection + spread))
        } else {
            coupled
        }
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
        if self.is_mixed() {
            return self.step_mixed(time_step);
        }
        self.stage.clone_from(&self.velocity);
        if let Some(warmth) = &mut self.warmth {
            warmth.stage.clone_from(&warmth.temperature);
        }
        for [start, previous] in STAGES {
            self.compute_rate();
            for axis in 0..3 {
                let (u, rate) = (&self.velocity[axis], &self.rate[axis]);
                self.compute.for_each_mut(&mut self.stage[axis], |i, w| {
                    *w = start * u[i] + previous * (*w + time_step * rate[i]);
                });
            }
            if let Some(warmth) = &mut self.warmth {
                let (t, rate) = (&warmth.temperature, &warmth.rate);
                self.compute.for_each_mut(&mut warmth.stage, |i, w| {
                    *w = start * t[i] + previous * (*w + time_step * rate[i]);
                });
            }
            self.project();
        }
        if !self.stage_is_finite() {
            // La viscosité turbulente suit l'état gardé.
            self.update_subgrid(false);
            return Err(FluidError::Diverged);
        }
        std::mem::swap(&mut self.velocity, &mut self.stage);
        if let Some(warmth) = &mut self.warmth {
            std::mem::swap(&mut warmth.temperature, &mut warmth.stage);
        }
        self.update_subgrid(false);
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
    ///
    /// Avec des corps ou un gaz dilatable : celle du dernier pas, nulle avant lui, et sans
    /// signification dans les corps. S'y ajoute [`Self::gas_pressure`].
    pub fn pressure(&self) -> Vec<f64> {
        if self.is_mixed() {
            return self.mixed_pressure();
        }
        let rate: Faces = std::array::from_fn(|axis| {
            let temperature = self.temperature();
            self.compute.map(self.grid.len(), |i| {
                self.face_rate(&self.velocity, temperature, axis, i)
            })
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
        if self.is_mixed() {
            return self.mixed_energy();
        }
        let mass = self.fluid.density * self.grid.cell_volume();
        0.5 * mass
            * self.compute.sum(self.grid.len(), |i| {
                self.velocity.iter().map(|u| u[i] * u[i]).sum()
            })
    }

    /// Plus grande divergence de la vitesse sur une maille, en 1/s, moins la dilatation
    /// d'un gaz : nulle aux arrondis près, ou à l'erreur de volume près avec des corps ou
    /// un gaz dilatable.
    pub fn max_divergence(&self) -> f64 {
        if self.is_mixed() {
            return self.mixed_divergence();
        }
        (0..self.grid.len())
            .map(|i| divergence(&self.grid, &self.velocity, i).abs())
            .fold(0.0, f64::max)
    }

    fn stage_is_finite(&self) -> bool {
        let mut warm = self.warmth.iter().flat_map(|w| &w.stage);
        self.stage.iter().flatten().all(|u| u.is_finite()) && warm.all(|t| t.is_finite())
    }

    /// Viscosité turbulente de l'étage courant (`staged`) ou de l'état.
    fn update_subgrid(&mut self, staged: bool) {
        let slip = self.slips();
        if let Some(subgrid) = &mut self.subgrid {
            let velocity = if staged { &self.stage } else { &self.velocity };
            subgrid.update(&self.compute, &self.links, velocity, slip);
        }
    }

    /// Dérivée de l'étage courant, sans la pression.
    fn compute_rate(&mut self) {
        self.update_subgrid(true);
        if let Some(warmth) = &mut self.warmth {
            let eddies = self.subgrid.as_ref().map(|s| (&s.viscosity[..], s.prandtl));
            warmth.compute_rate(&self.compute, &self.links, &self.stage, eddies);
        }
        let mut rate = std::mem::take(&mut self.rate);
        for (axis, values) in rate.iter_mut().enumerate() {
            let temperature = self.warmth.as_ref().map(|w| &w.stage[..]);
            self.compute.for_each_mut(values, |i, r| {
                *r = self.face_rate(&self.stage, temperature, axis, i);
            });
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

    /// `−∇·(u u) + ν ∇²u + ∇·(2 ν_t S) + (1 − β (T − T₀)) g` pour la composante `a`, à la face basse de la
    /// maille `i` ; 0 sur une paroi.
    fn face_rate(&self, velocity: &Faces, temperature: Option<&[f64]>, a: usize, i: usize) -> f64 {
        let grid = &self.grid;
        let at = grid.coordinates(i);
        let Some(behind) = grid.previous(i, a, at[a]) else {
            return 0.0;
        };
        let nu = self.fluid.kinematic_viscosity();
        let u = &velocity[a];
        let here = u[i];
        let mut rate = self.acceleration[a];
        if let (Some(warmth), Some(temperature)) = (&self.warmth, temperature) {
            rate -= self.acceleration[a] * warmth.lift(temperature, i, behind);
        }
        if let Some(subgrid) = &self.subgrid {
            rate += subgrid.force(&self.links, velocity, self.slips(), a, i);
        }
        if let Some(blow) = &self.blow {
            rate += blow[a][i] / self.fluid.density;
        }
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

/// Composante `a` de la vitesse à la face basse de la maille `at`, qui peut être hors
/// de la grille d'une maille : image périodique, ou valeur qui place la vitesse de la
/// paroi à mi-distance (la même qu'à l'intérieur si le fluide glisse, `slip`).
pub(crate) fn beyond(grid: &Grid, velocity: &Faces, slip: bool, a: usize, at: [isize; 3]) -> f64 {
    let [nx, ny, nz] = grid.cells;
    // Loin des bords, le cas courant : lecture directe.
    if (1..nx as isize).contains(&at[0])
        && (1..ny as isize).contains(&at[1])
        && (1..nz as isize).contains(&at[2])
    {
        let [x, y, z] = at.map(|c| c as usize);
        return velocity[a][x + nx * (y + ny * z)];
    }
    let mut inside = [0; 3];
    // La valeur cherchée est `offset + sign × valeur intérieure`.
    let (mut offset, mut sign) = (0.0, 1.0);
    for b in 0..3 {
        let n = grid.cells[b] as isize;
        inside[b] = match grid.boundaries[b] {
            Boundary::Periodic => at[b].rem_euclid(n) as usize,
            Boundary::Walls { .. } if a == b => {
                if at[b] <= 0 || at[b] >= n {
                    return offset;
                }
                at[b] as usize
            }
            Boundary::Walls { low, high } => {
                if !slip && !(0..n).contains(&at[b]) {
                    let wall = if at[b] < 0 { low[a] } else { high[a] };
                    offset += sign * 2.0 * wall;
                    sign = -sign;
                }
                at[b].clamp(0, n - 1) as usize
            }
        };
    }
    offset + sign * velocity[a][inside[0] + nx * (inside[1] + ny * inside[2])]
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
