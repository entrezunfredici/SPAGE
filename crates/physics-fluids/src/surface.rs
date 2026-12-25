//! Liquide à surface libre : vagues, chutes, éclaboussures. Voir
//! `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use engine_core::{Compute, DVec3};

use crate::{
    Boundary, FluidError, Grid,
    conjugate::Pressure,
    flow::{Faces, divergence},
    interface::{NEGLIGIBLE, surface_distance, transport},
};

/// Volume qui peut entrer dans une maille, en part de maille, entre deux choix
/// des mailles sous pression : au-delà, une fraction pourrait sortir de [0 ; 1].
const LARGEST_INFLOW: f64 = 0.5;

/// Couches de vitesses prolongées au-delà du liquide : une pour le transport,
/// deux pour les différences décalées, une de marge pour le déplacement.
const LAYERS: usize = 4;

/// Liquide non visqueux de masse volumique constante, entouré de vide.
#[derive(Debug, Clone)]
pub struct FreeSurfaceFlow {
    grid: Grid,
    density: f64,
    gravity: DVec3,
    compute: Compute,
    time: f64,
    state: State,
}

/// Ce qu'un pas modifie.
#[derive(Debug, Clone)]
struct State {
    /// Part de liquide de chaque maille.
    fraction: Vec<f64>,
    /// Vitesse aux faces basses, prolongée un peu au-delà du liquide.
    velocity: Faces,
    /// Mailles dont la pression a été calculée au dernier pas : divergence nulle.
    pressurized: Vec<bool>,
    /// Pression moyenne du dernier pas, divisée par la masse volumique.
    pressure: Vec<f64>,
    /// Durée du dernier pas, en s.
    last_step: f64,
}

impl FreeSurfaceFlow {
    /// Liquide de masse volumique `density` (kg/m³), soumis à `gravity` (m/s²),
    /// occupant la part `fraction` de chaque maille ([`Grid::fractions`]) et
    /// partant de `velocity(x)` (m/s), dont la divergence est retirée.
    pub fn new(
        grid: Grid,
        density: f64,
        gravity: DVec3,
        fraction: Vec<f64>,
        velocity: impl Fn(DVec3) -> DVec3,
    ) -> Result<Self, FluidError> {
        if !(density.is_finite() && density > 0.0) {
            return Err(FluidError::InvalidInput(
                "masse volumique strictement positive",
            ));
        }
        if !gravity.is_finite() {
            return Err(FluidError::InvalidInput("pesanteur finie"));
        }
        if fraction.len() != grid.len() || !fraction.iter().all(|c| (0.0..=1.0).contains(c)) {
            return Err(FluidError::InvalidInput(
                "une fraction de liquide entre 0 et 1 par maille",
            ));
        }
        if fraction.iter().all(|c| *c > 0.5) {
            return Err(FluidError::InvalidInput("une surface : boîte pleine"));
        }
        let still = grid.boundaries.iter().all(|b| match b {
            Boundary::Periodic => true,
            Boundary::Walls { low, high } => *low == DVec3::ZERO && *high == DVec3::ZERO,
        });
        if !still {
            return Err(FluidError::InvalidGrid(
                "parois immobiles : un liquide sans viscosité y glisse",
            ));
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
        let mut flow = Self {
            grid,
            density,
            gravity,
            compute: Compute::new(),
            time: 0.0,
            state: State {
                pressurized: fraction.iter().map(|c| *c > 0.5).collect(),
                fraction,
                velocity,
                pressure: vec![0.0; n],
                last_step: 0.0,
            },
        };
        let mut start = flow.state.clone();
        let system = flow.system(&start);
        let mut potential = vec![0.0; n];
        // Durée fictive : la tolérance n'a pas encore de pas auquel se rapporter.
        let scale = 1.0 / flow.largest_inflow(&start.velocity).max(1e-12);
        flow.project(&system, &mut start, &mut potential, scale)?;
        flow.state = start;
        Ok(flow)
    }

    /// Politique de calcul parallèle ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Avance de `duration` (s), en autant de pas que nécessaire ; rend leur
    /// nombre. En cas d'erreur, l'état est celui du dernier pas réussi.
    pub fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(FluidError::InvalidInput("durée strictement positive"));
        }
        let start = self.time;
        let (mut done, mut steps) = (0.0, 0);
        while done < duration {
            let (left, most) = (duration - done, self.next_step());
            // Les deux derniers pas se partagent le reste : aucun n'est minuscule.
            let (mut step, mut last) = if left <= most {
                (left, true)
            } else {
                (most.min(0.5 * left), false)
            };
            let mut halvings = 0;
            // Un choc accélère le liquide pendant le pas : le refaire plus court.
            self.state = loop {
                match self.stepped(step) {
                    Ok(Some(state)) => break state,
                    Ok(None) if halvings < 30 => {
                        (step, last, halvings) = (0.5 * step, false, halvings + 1);
                    }
                    Ok(None) => return Err(FluidError::Diverged),
                    Err(error) => return Err(error),
                }
            };
            steps += 1;
            done = if last { duration } else { done + step };
            self.time = start + done;
        }
        Ok(steps)
    }

    /// La grille.
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// Masse volumique, en kg/m³.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Temps simulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Part de liquide de chaque maille, entre 0 et 1.
    pub fn fraction(&self) -> &[f64] {
        &self.state.fraction
    }

    /// Volume total de liquide, en m³.
    pub fn volume(&self) -> f64 {
        let c = &self.state.fraction;
        self.grid.cell_volume() * self.compute.sum(c.len(), |i| c[i])
    }

    /// Composante `axis` de la vitesse (m/s), à la face basse de chaque maille
    /// ([`Grid::face_center`]). Sans signification loin du liquide.
    pub fn velocity(&self, axis: usize) -> &[f64] {
        &self.state.velocity[axis]
    }

    /// Pression moyenne sur le dernier pas (Pa) au centre des mailles, relative à
    /// celle du vide ; nulle hors du liquide, et avant le premier pas.
    pub fn pressure(&self) -> Vec<f64> {
        let p = &self.state.pressure;
        self.compute.map(p.len(), |i| p[i] * self.density)
    }

    /// Plus grande divergence de la vitesse sur une maille de liquide, en 1/s.
    pub fn max_divergence(&self) -> f64 {
        (0..self.grid.len())
            .filter(|&i| self.state.pressurized[i])
            .map(|i| divergence(&self.grid, &self.state.velocity, i).abs())
            .fold(0.0, f64::max)
    }

    /// Plus grand débit entrant dans une maille, ou sortant, en parts de maille
    /// par seconde.
    fn largest_inflow(&self, velocity: &Faces) -> f64 {
        let grid = &self.grid;
        let flows = self.compute.map(grid.len(), |i| {
            let at = grid.coordinates(i);
            let (mut inflow, mut outflow) = (0.0, 0.0);
            for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
                let low = velocity[a][i];
                let high = grid.next(i, a, at[a]).map_or(0.0, |j| velocity[a][j]);
                inflow += (low.max(0.0) - high.min(0.0)) / grid.spacing[a];
                outflow += (high.max(0.0) - low.min(0.0)) / grid.spacing[a];
            }
            f64::max(inflow, outflow)
        });
        flows.into_iter().fold(0.0, f64::max)
    }

    /// Durée du prochain pas, en s.
    fn next_step(&self) -> f64 {
        let rate = self.largest_inflow(&self.state.velocity);
        // Le même champ sert à la fin du pas précédent et au début de celui-ci.
        let transport = 2.0 * LARGEST_INFLOW / rate - self.state.last_step;
        // Vise un peu moins, pour que l'accélération pendant le pas passe.
        let margin = 0.8 * LARGEST_INFLOW / rate;
        // Une vague de la taille d'une maille : ω² ≈ √2 π g / h, stable si
        // ω dt < 2. Une chute depuis le repos reste aussi bornée.
        let fall: f64 = (0..3)
            .filter(|&a| !self.grid.is_invariant(a))
            .map(|a| self.gravity[a].abs() / self.grid.spacing[a])
            .sum();
        transport.min(margin).min(0.5 / fall.sqrt())
    }

    /// État après `dt`, ou `None` si le liquide a trop accéléré pour ce pas.
    fn stepped(&self, dt: f64) -> Result<Option<State>, FluidError> {
        let mut state = self.state.clone();
        self.drift(&mut state, 0.5 * dt, false);
        // La surface est à mi-pas : elle fixe le domaine de la pression.
        state.pressurized = state.fraction.iter().map(|c| *c > 0.5).collect();
        let system = self.system(&state);
        // Runge-Kutta d'ordre 2 de Shu et Osher, avec projection à chaque étage.
        let start = state.velocity.clone();
        let mut potential: Vec<f64> = state.pressure.iter().map(|p| p * dt).collect();
        self.kick(&mut state, dt);
        self.project(&system, &mut state, &mut potential, dt)?;
        let first = potential.clone();
        self.kick(&mut state, dt);
        for (u, start) in state.velocity.iter_mut().zip(&start) {
            self.compute
                .for_each_mut(u, |i, u| *u = 0.5 * (start[i] + *u));
        }
        for p in &mut potential {
            *p *= 0.5;
        }
        self.project(&system, &mut state, &mut potential, dt)?;
        state.pressure = self
            .compute
            .map(first.len(), |i| (0.5 * first[i] + potential[i]) / dt);
        state.last_step = dt;
        if state.velocity.iter().flatten().any(|u| !u.is_finite()) {
            return Err(FluidError::Diverged);
        }
        if self.largest_inflow(&state.velocity) * dt > LARGEST_INFLOW {
            return Ok(None);
        }
        self.drift(&mut state, 0.5 * dt, true);
        Ok(Some(state))
    }

    /// Déplace la surface.
    fn drift(&self, state: &mut State, dt: f64, reversed: bool) {
        transport(
            &self.grid,
            &self.compute,
            &mut state.fraction,
            &state.velocity,
            &state.pressurized,
            dt,
            reversed,
        );
        // Les bornes sont tenues aux arrondis près.
        for c in &mut state.fraction {
            *c = c.clamp(0.0, 1.0);
        }
    }

    fn system(&self, state: &State) -> Pressure {
        Pressure::new(
            &self.grid,
            &self.compute,
            &state.fraction,
            &state.pressurized,
        )
    }

    /// Ajoute à la vitesse l'effet de l'advection et de la pesanteur, là où du
    /// liquide touche la face.
    fn kick(&self, state: &mut State, dt: f64) {
        let grid = &self.grid;
        let (u, c) = (&state.velocity, &state.fraction);
        let kicked: Faces = std::array::from_fn(|axis| {
            self.compute.map(grid.len(), |i| {
                let before = grid.previous(i, axis, grid.coordinates(i)[axis]);
                match before {
                    Some(j) if c[i].max(c[j]) > NEGLIGIBLE => {
                        u[axis][i] + dt * (self.gravity[axis] - self.advection(u, axis, i))
                    }
                    _ => u[axis][i],
                }
            })
        });
        state.velocity = kicked;
    }

    /// `(u·∇) u` pour la composante `a` à la face `i`, qui n'est pas une paroi.
    /// Forme non conservative : une vitesse uniforme n'est pas altérée, même là
    /// où les vitesses prolongées n'ont pas une divergence nulle.
    fn advection(&self, velocity: &Faces, a: usize, i: usize) -> f64 {
        let grid = &self.grid;
        let at = grid.coordinates(i);
        let u = &velocity[a];
        let here = u[i];
        let behind = grid.previous(i, a, at[a]).unwrap_or(i);
        let mut sum = 0.0;
        for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
            let (next, previous) = (grid.next(i, b, at[b]), grid.previous(i, b, at[b]));
            // Au-delà d'une paroi : rien ne la traverse, et le liquide y glisse.
            let outside = if a == b { 0.0 } else { here };
            let after = next.map_or(outside, |j| u[j]);
            let before = previous.map_or(outside, |j| u[j]);
            let far = |j, forward| grid.neighbor(j, b, forward);
            let far_after = next.and_then(|j| far(j, true)).map_or(after, |k| u[k]);
            let far_before = previous
                .and_then(|j| far(j, false))
                .map_or(before, |k| u[k]);
            let (outgoing, incoming) = if a == b {
                (0.5 * (here + after), 0.5 * (before + here))
            } else {
                let carrier = &velocity[b];
                (
                    next.map_or(0.0, |j| 0.5 * (carrier[j] + carrier[j + behind - i])),
                    previous.map_or(0.0, |_| 0.5 * (carrier[i] + carrier[behind])),
                )
            };
            let high = upwind(outgoing, [before, here, after, far_after]);
            let low = upwind(incoming, [far_before, before, here, after]);
            sum += (outgoing * (high - here) - incoming * (low - here)) / grid.spacing[b];
        }
        sum
    }

    /// Rend la divergence nulle dans les mailles sous pression, puis prolonge la
    /// vitesse hors d'elles. `potential` part d'une estimation.
    fn project(
        &self,
        system: &Pressure,
        state: &mut State,
        potential: &mut [f64],
        dt: f64,
    ) -> Result<(), FluidError> {
        /// Erreur de volume tolérée par maille et par pas, en parts de maille.
        const VOLUME_ERROR: f64 = 1e-11;
        let grid = &self.grid;
        let (c, full) = (&state.fraction, &state.pressurized);
        let source = self
            .compute
            .map(grid.len(), |i| -divergence(grid, &state.velocity, i));
        system
            .solve(&self.compute, &source, potential, VOLUME_ERROR / dt)
            .map_err(|_| FluidError::Diverged)?;
        for (axis, u) in state.velocity.iter_mut().enumerate() {
            if grid.is_invariant(axis) {
                continue;
            }
            let h = grid.spacing[axis];
            self.compute.for_each_mut(u, |i, u| {
                let Some(j) = grid.previous(i, axis, grid.coordinates(i)[axis]) else {
                    return;
                };
                *u -= match (full[j], full[i]) {
                    (true, true) => (potential[i] - potential[j]) / h,
                    (true, false) => {
                        -potential[j] / (h * surface_distance(grid, c, [j, i], axis, true))
                    }
                    (false, true) => {
                        potential[i] / (h * surface_distance(grid, c, [i, j], axis, false))
                    }
                    (false, false) => 0.0,
                };
            });
        }
        self.extend(state);
        Ok(())
    }

    /// Donne une vitesse aux faces voisines du liquide. Une maille moins qu'à
    /// moitié pleine et isolée n'a pas de pression : elle suit sa chute libre.
    fn extend(&self, state: &mut State) {
        let grid = &self.grid;
        let (c, full) = (&state.fraction, &state.pressurized);
        for (axis, u) in state.velocity.iter_mut().enumerate() {
            let before = |i: usize| grid.previous(i, axis, grid.coordinates(i)[axis]);
            let mut known = self
                .compute
                .map(u.len(), |i| before(i).is_some_and(|j| full[i] || full[j]));
            self.spread(axis, u, &mut known, 2, true);
            // Une face vers laquelle aucun liquide ne va n'a pas de vitesse propre.
            for i in 0..u.len() {
                let donor = if u[i] > 0.0 { before(i) } else { Some(i) };
                known[i] |= before(i).is_some() && donor.is_some_and(|j| c[j] > NEGLIGIBLE);
            }
            self.spread(axis, u, &mut known, LAYERS, false);
            for (u, known) in u.iter_mut().zip(known) {
                if !known {
                    *u = 0.0;
                }
            }
        }
    }

    /// Prolonge `u` de `layers` couches de faces, par moyenne des voisines connues.
    fn spread(&self, axis: usize, u: &mut [f64], known: &mut [bool], layers: usize, linear: bool) {
        let grid = &self.grid;
        for _ in 0..layers {
            let (values, sources) = (&*u, &*known);
            let found = self.compute.map(values.len(), |i| {
                let at = grid.coordinates(i);
                if sources[i] || grid.is_wall_face(axis, at[axis]) {
                    return None;
                }
                let (mut sum, mut count) = (0.0, 0.0);
                for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
                    for forward in [false, true] {
                        let source = |i| grid.neighbor(i, b, forward).filter(|&j| sources[j]);
                        let Some(j) = source(i) else { continue };
                        // Droite passant par les deux faces suivantes.
                        let far = if linear { source(j) } else { None };
                        sum += far.map_or(values[j], |k| 2.0 * values[j] - values[k]);
                        count += 1.0;
                    }
                }
                (count > 0.0).then(|| sum / count)
            });
            for (i, value) in found.into_iter().enumerate() {
                if let Some(value) = value {
                    (u[i], known[i]) = (value, true);
                }
            }
        }
    }
}

/// Valeur transportée entre `v[1]` et `v[2]` : interpolation du côté d'où vient
/// le liquide, limitée pour ne pas créer d'oscillation (limiteur MC).
fn upwind(speed: f64, v: [f64; 4]) -> f64 {
    let (from, back, front) = if speed > 0.0 {
        (v[1], v[1] - v[0], v[2] - v[1])
    } else {
        (v[2], v[2] - v[3], v[1] - v[2])
    };
    if back * front <= 0.0 {
        return from;
    }
    let slope = (2.0 * back.abs())
        .min(2.0 * front.abs())
        .min(0.5 * (back + front).abs());
    from + 0.5 * slope.copysign(back)
}
