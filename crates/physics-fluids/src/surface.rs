//! Liquide à surface libre : vagues, chutes, éclaboussures. Voir
//! `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use std::collections::BTreeSet;

use engine_core::{Compute, DQuat, DVec3};
use physics_dynamics::{Density, DynamicViscosity, Fluid};

use crate::{
    Body, Boundary, FluidError, Grid, LiquidHeat, ThermalWall,
    body::{Immersion, Surroundings, hidden, open_volumes},
    conjugate::{Pressure, Tension},
    curvature::curvature,
    flow::{Faces, divergence},
    interface::{self, NEGLIGIBLE, surface_distance, transport},
    layers::Light,
    melt::{self, Warmth},
    viscous::{Motion, Viscous},
};

/// Volume qui peut entrer dans une maille, en part de maille, entre deux choix
/// des mailles sous pression : au-delà, une fraction pourrait sortir de [0 ; 1].
const LARGEST_INFLOW: f64 = 0.5;

/// Mailles à partir desquelles une boucle au travail lourd est répartie sur les fils.
pub(crate) const HEAVY: usize = 512;

/// Part libre sous laquelle une face est une fente, trop fine pour la grille.
const SLIT: f64 = 0.1;

/// Vitesse d'une fente, par rapport à l'eau libre voisine et aux corps. Contre une boule, l'eau va
/// une fois et demie plus vite qu'au loin.
const FASTEST_SLIT: f64 = 2.0;

/// Pas trop petit, en part du plus long pas stable : la vitesse s'est emballée.
const SMALLEST_STEP: f64 = 1e-4;

/// Avance, en pas, de la forme où se lit la courbure. Elle amortit une ride de
/// pulsation ω d'un facteur `1 − LEAD (ω dt)² / 2` par pas : assez pour celles d'une
/// maille, qui sinon s'amplifient, et presque rien pour les autres.
const LEAD: f64 = 0.2;

/// Couches de vitesses prolongées au-delà du liquide : une pour le transport,
/// deux pour les différences décalées, une de marge pour le déplacement.
const LAYERS: usize = 4;

/// Liquide de masse volumique constante, entouré de vide. Non visqueux par défaut.
#[derive(Debug, Clone)]
pub struct FreeSurfaceFlow {
    pub(crate) grid: Grid,
    pub(crate) density: f64,
    friction: Friction,
    /// Tension de surface, en N/m.
    tension: f64,
    /// Erreur de volume tolérée par maille et par pas, en parts de maille.
    volume_error: f64,
    pub(crate) gravity: DVec3,
    pub(crate) compute: Compute,
    time: f64,
    pub(crate) state: State,
}

/// Ce que la viscosité dynamique (Pa·s) freine.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Friction {
    None,
    /// Les corps seuls, par une loi.
    Drag(f64),
    /// Le liquide, les parois et les corps, par le calcul.
    Resolved(f64),
}

/// Ce qu'un pas modifie.
#[derive(Debug, Clone)]
pub(crate) struct State {
    /// Part de liquide de chaque maille.
    pub(crate) fraction: Vec<f64>,
    /// Vitesse aux faces basses, prolongée un peu au-delà du liquide.
    pub(crate) velocity: Faces,
    /// Mailles dont la pression a été calculée au dernier pas : divergence nulle.
    pub(crate) pressurized: Vec<bool>,
    /// Pression moyenne du dernier pas, divisée par la masse volumique.
    pressure: Vec<f64>,
    /// Part de cette pression due au frottement visqueux.
    viscous_pressure: Vec<f64>,
    /// Durée du dernier pas, en s.
    last_step: f64,
    pub(crate) bodies: Vec<Body>,
    /// Place des corps au milieu du dernier pas.
    immersion: Immersion,
    /// Vitesse qui transporte la surface : celle du liquide, mêlée à celle des
    /// corps là où ils couvrent les faces. Divergence nulle comme elle.
    pub(crate) carrier: Faces,
    /// Part libre de chaque maille au milieu du dernier pas ; vide sans corps.
    pub(crate) open: Vec<f64>,
    /// Volume à conserver, en mailles, quand il y a des corps ; `None` : à mesurer.
    pub(crate) volume: Option<f64>,
    /// Chaleur du liquide ; `None` : il n'en a pas.
    pub(crate) warmth: Option<Warmth>,
    /// Second liquide, qui flotte ; jamais avec `warmth`.
    pub(crate) light: Option<Light>,
    /// Vrai si l'appelant a changé un corps ou versé du liquide depuis le dernier pas.
    pub(crate) disturbed: bool,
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
            friction: Friction::None,
            tension: 0.0,
            volume_error: 1e-11,
            gravity,
            compute: Compute::new(),
            time: 0.0,
            state: State {
                pressurized: fraction.iter().map(|c| *c > 0.5).collect(),
                fraction,
                carrier: velocity.clone(),
                velocity,
                pressure: vec![0.0; n],
                viscous_pressure: vec![0.0; n],
                last_step: 0.0,
                bodies: Vec::new(),
                immersion: Immersion::default(),
                open: Vec::new(),
                volume: None,
                warmth: None,
                light: None,
                disturbed: false,
            },
        };
        flow.settle()?;
        Ok(flow)
    }

    /// Freine les corps par la traînée d'un liquide de viscosité dynamique
    /// `viscosity` (Pa·s), et rend l'impulsion au liquide
    /// ([`physics_dynamics::drag_force`]). Le liquide lui-même reste non visqueux :
    /// pour de l'eau, dont la couche freinée est plus fine que la grille.
    pub fn with_drag(mut self, viscosity: f64) -> Result<Self, FluidError> {
        if !(viscosity.is_finite() && viscosity > 0.0) {
            return Err(FluidError::InvalidInput("viscosité strictement positive"));
        }
        self.friction = Friction::Drag(viscosity);
        Ok(self)
    }

    /// Calcule le frottement d'un liquide de viscosité dynamique `viscosity` (Pa·s),
    /// qui adhère alors aux parois et aux corps. Remplace [`Self::with_drag`] : pour
    /// un liquide épais (miel, lave), dont la grille voit les couches freinées.
    pub fn with_viscosity(mut self, viscosity: f64) -> Result<Self, FluidError> {
        if !(viscosity.is_finite() && viscosity > 0.0) {
            return Err(FluidError::InvalidInput("viscosité strictement positive"));
        }
        self.friction = Friction::Resolved(viscosity);
        Ok(self)
    }

    /// Ajoute la tension de surface `tension` (N/m) entre le liquide et le vide. La
    /// surface touche les parois à angle droit ; un corps n'est tiré que par la
    /// pression qu'elle crée. Le pas est alors limité par les plus petites rides.
    pub fn with_surface_tension(mut self, tension: f64) -> Result<Self, FluidError> {
        if !(tension.is_finite() && tension > 0.0) {
            return Err(FluidError::InvalidInput(
                "tension de surface strictement positive",
            ));
        }
        self.tension = tension;
        Ok(self)
    }

    /// Donne au liquide sa chaleur, et la température `temperature(x)` (K). Il fond ou
    /// durcit, se refroidit à l'air et chauffe les corps qui ont une température
    /// ([`Body::with_heat`]). Sa masse volumique ne change pas. Il ne bout qu'avec
    /// [`LiquidHeat::with_boiling`].
    pub fn with_heat(
        mut self,
        heat: LiquidHeat,
        temperature: impl Fn(DVec3) -> f64,
    ) -> Result<Self, FluidError> {
        if self.state.light.is_some() {
            return Err(FluidError::InvalidInput(
                "second liquide ou chaleur, pas les deux",
            ));
        }
        let warmth = Warmth::new(heat, &self.grid, temperature)?;
        if warmth.has_viscosity() {
            let viscosities = warmth.viscosities(&self.compute, 0.0);
            if !viscosities.iter().all(|v| v.is_finite() && *v > 0.0) {
                return Err(FluidError::InvalidInput("viscosité strictement positive"));
            }
            self.friction = Friction::Resolved(viscosities[0]);
        }
        self.state.warmth = Some(warmth);
        Ok(self)
    }

    /// Température moyenne de chaque maille, en K ; `None` sans [`Self::with_heat`]. Sans
    /// signification hors du liquide.
    pub fn temperature(&self) -> Option<Vec<f64>> {
        let warmth = self.state.warmth.as_ref()?;
        Some((self.compute).map(self.grid.len(), |i| warmth.temperature(i)))
    }

    /// Température (K) de la surface libre au début du dernier pas, dans les mailles qui en
    /// ont une ; ailleurs, celle de la maille.
    pub fn skin_temperature(&self) -> Option<&[f64]> {
        self.state.warmth.as_ref().map(|w| &*w.skin)
    }

    /// Part fondue de chaque maille, de 0 (solide) à 1 (liquide).
    pub fn liquid_share(&self) -> Option<Vec<f64>> {
        let warmth = self.state.warmth.as_ref()?;
        Some((self.compute).map(self.grid.len(), |i| warmth.liquid_share(i)))
    }

    /// Change la paroi haute (`high`) ou basse de l'axe `axis`, vue par la chaleur. Sans
    /// effet sans [`Self::with_heat`].
    pub fn set_thermal_wall(&mut self, axis: usize, high: bool, wall: ThermalWall) {
        if let Some(warmth) = &mut self.state.warmth {
            warmth.heat.set_wall(axis, high, wall);
        }
    }

    /// Part du volume de chaque maille prise par la vapeur ; `None` sans chaleur.
    pub fn void_fraction(&self) -> Option<Vec<f64>> {
        let warmth = self.state.warmth.as_ref()?;
        let cell = self.grid.cell_volume();
        Some((self.compute).map(self.grid.len(), |i| warmth.void(i, cell)))
    }

    /// Masse de vapeur (kg) sortie du liquide depuis le départ.
    pub fn evaporated(&self) -> f64 {
        self.state.warmth.as_ref().map_or(0.0, |w| w.evaporated)
    }

    /// Énergie thermique du liquide, en J : nulle au début de la fusion.
    pub fn heat_content(&self) -> Option<f64> {
        let warmth = self.state.warmth.as_ref()?;
        Some(
            warmth
                .due
                .unwrap_or_else(|| self.heat_of(&self.state, warmth)),
        )
    }

    /// Énergie (J) des mailles, sans la part prise par les corps.
    pub(crate) fn heat_of(&self, state: &State, warmth: &Warmth) -> f64 {
        let (c, open) = (&state.fraction, &state.open);
        let own = |i: usize| c[i] * open.get(i).copied().unwrap_or(1.0) * warmth.energy[i];
        self.compute.sum(c.len(), own) * self.density * self.grid.cell_volume() + warmth.latent()
    }

    /// Chaleur (J) reçue par le liquide depuis le départ : air, parois et corps, moins
    /// celle que la vapeur emporte.
    pub fn heat_received(&self) -> Option<f64> {
        self.state.warmth.as_ref().map(|w| w.received)
    }

    /// Plonge ou pose un corps ; rend son rang. Avant le premier pas, le liquide
    /// qui s'y trouvait est ignoré ; ensuite, il est déplacé : le niveau monte.
    pub fn add_body(&mut self, body: Body) -> usize {
        self.state.volume = (self.time > 0.0).then(|| self.due_volume());
        let heat = self.heat_content().filter(|_| self.time > 0.0);
        if let Some(warmth) = &mut self.state.warmth {
            warmth.due = heat;
        }
        self.state.bodies.push(body);
        self.state.disturbed = true;
        self.state.bodies.len() - 1
    }

    /// Retire un corps ; les suivants reculent d'un rang. Le liquide prend sa place.
    pub fn remove_body(&mut self, rank: usize) -> Body {
        self.replace_body(rank, 0.0, 0.0)
    }

    /// Retire un corps ; le liquide prend sa place, avec `mass` (kg) et `energy` (J) en plus.
    fn replace_body(&mut self, rank: usize, mass: f64, energy: f64) -> Body {
        let volume = self.due_volume() + mass / (self.density * self.grid.cell_volume());
        let heat = self.heat_content().map(|heat| heat + energy);
        let near = self.beside(&self.state.bodies[rank]);
        let mut state = self.state.clone();
        let body = state.bodies.remove(rank);
        state.open = open_volumes(&self.grid, &self.compute, &state.bodies);
        self.restore_volume(&mut state.fraction, &state.open, volume);
        state.volume = Some(volume);
        if let Some(warmth) = &mut state.warmth {
            warmth.due = heat;
        }
        self.balance_heat(&mut state, &near);
        state.disturbed = true;
        self.state = state;
        body
    }

    /// Rend au liquide la chaleur qui lui est due, dans les mailles `near`.
    fn balance_heat(&self, state: &mut State, near: &[usize]) {
        let Some(mut warmth) = state.warmth.take() else {
            return;
        };
        let now = self.heat_of(state, &warmth);
        let extra = *warmth.due.get_or_insert(now) - now;
        let full = self.density * self.grid.cell_volume();
        warmth.share(&state.fraction, &state.open, near, full, extra);
        state.warmth = Some(warmth);
    }

    /// Volume que le liquide doit avoir, en mailles : celui d'un corps qui fond n'y est
    /// ajouté qu'au pas suivant.
    fn due_volume(&self) -> f64 {
        let due = self.state.volume.filter(|_| !self.state.bodies.is_empty());
        due.unwrap_or_else(|| self.volume() / self.grid.cell_volume())
    }

    /// Rangs des corps qui fondent et sont devenus trop petits pour la grille : à verser dans
    /// le liquide par [`Self::absorb_body`].
    pub fn molten_bodies(&self) -> Vec<usize> {
        let finest = self.grid.spacing.into_iter().fold(f64::MAX, f64::min);
        let gone = |body: &Body| {
            (body.melting.as_ref()).is_some_and(|m| body.temperature >= m.range()[0])
                && body.radius() < 0.5 * finest
        };
        (0..self.state.bodies.len())
            .filter(|&k| gone(&self.state.bodies[k]))
            .collect()
    }

    /// Verse dans le liquide la matière d'un corps qui fond ([`Body::with_melting`]), et
    /// l'enlève ; les suivants reculent d'un rang. Le liquide voisin paie la chaleur qui
    /// manque pour le fondre. Sans chaleur, ou s'il ne fond pas, comme
    /// [`Self::remove_body`].
    pub fn absorb_body(&mut self, rank: usize) -> Body {
        let body = &self.state.bodies[rank];
        let Some(melting) = body.melting.filter(|_| self.state.warmth.is_some()) else {
            return self.remove_body(rank);
        };
        let (mass, cold) = (body.mass(), body.temperature - melting.range()[0]);
        self.replace_body(rank, mass, mass * melting.solid_capacity() * cold)
    }

    /// Mailles libres qui bordent un corps.
    fn beside(&self, body: &Body) -> Vec<usize> {
        let grid = &self.grid;
        let widest = (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .fold(0.0, |m: f64, a| m.max(grid.spacing[a]));
        let mut cells = body.cells_within(grid, widest);
        cells.retain(|&i| (0.0..widest).contains(&body.distance(grid.cell_center(i)).0));
        cells
    }

    /// Ajoute au liquide `mass` (kg) d'énergie `energy` (J), venue d'un corps qui lui laisse
    /// `freed` (m³). Le niveau monte au prochain [`Self::immerse`] ; la chaleur se corrige
    /// dans les mailles `near`.
    fn pour(&self, state: &mut State, near: &[usize], mass: f64, freed: f64, energy: f64) {
        let full = self.density * self.grid.cell_volume();
        if let Some(volume) = &mut state.volume {
            *volume += mass / full;
        }
        let Some(warmth) = &mut state.warmth else {
            return;
        };
        let c = &state.fraction;
        // La place laissée prend l'énergie des voisines, et la surface qui monte, la sienne.
        let cut = (0..c.len()).filter(|&i| c[i].min(1.0 - c[i]) > NEGLIGIBLE);
        let surface = warmth.mean(c, cut).unwrap_or(0.0);
        warmth.due = warmth.due.map(|due| due + energy);
        let around = warmth.mean(c, near.iter().copied()).unwrap_or(surface);
        let filled = self.density * freed;
        let extra = energy - filled * around - (mass - filled) * surface;
        warmth.share(c, &state.open, near, full, extra);
    }

    /// Fait fondre les corps assez chauds : leur matière passe au liquide.
    fn thaw(&self, state: &mut State) {
        /// Part d'un corps fondue au plus en un pas.
        const MOST: f64 = 0.5;
        for k in 0..state.bodies.len() {
            let near = self.beside(&state.bodies[k]);
            let body = &mut state.bodies[k];
            let before = body.volume();
            let mass = body.melt(MOST);
            if let Some(melting) = body.melting.filter(|_| mass > 0.0) {
                let freed = before - body.volume();
                self.pour(state, &near, mass, freed, mass * melting.molten_energy());
            }
        }
    }

    /// Recale un corps d'un écart négligeable, sans réaccorder le liquide : ce
    /// serait l'amortir. Pour un vrai déplacement, [`Self::bodies_mut`].
    pub fn nudge_body(
        &mut self,
        rank: usize,
        [position, velocity, angular_velocity]: [DVec3; 3],
        orientation: DQuat,
    ) {
        let body = &mut self.state.bodies[rank];
        (body.position, body.orientation) = (position, orientation);
        (body.velocity, body.angular_velocity) = (velocity, angular_velocity);
    }

    /// Charge un corps d'une force (N) et d'un moment (N·m) extérieurs constants,
    /// sans réaccorder le liquide.
    pub fn load_body(&mut self, rank: usize, load: DVec3, torque: DVec3) {
        let body = &mut self.state.bodies[rank];
        (body.load, body.torque) = (load, torque);
    }

    /// Les corps, dans l'ordre d'ajout.
    pub fn bodies(&self) -> &[Body] {
        &self.state.bodies
    }

    /// Les corps, pour changer leur charge ou leur mouvement : le liquide
    /// s'adapte au début du prochain `advance`.
    pub fn bodies_mut(&mut self) -> &mut [Body] {
        self.state.disturbed = true;
        &mut self.state.bodies
    }

    /// Accorde les vitesses du liquide et des corps, sans avancer le temps : une
    /// divergence, ou un corps qui traverse le liquide, est retirée par un choc.
    fn settle(&mut self) -> Result<(), FluidError> {
        let mut state = self.state.clone();
        self.immerse(&mut state);
        let system = self.system(&state, 0.0);
        let mut potential = vec![0.0; self.grid.len()];
        // Durée fictive : la tolérance n'a pas encore de pas auquel se rapporter.
        state.carrier = state
            .immersion
            .mix(&self.grid, &state.bodies, &state.velocity);
        let scale = 1.0 / self.largest_inflow(&state.carrier).max(1e-12);
        self.project(&system, &mut state, &mut potential, scale, 0.0)?;
        for (body, [push, turn]) in state.bodies.iter_mut().zip(system.impulses(&potential)) {
            body.received[0] += push;
            body.received[1] += turn;
        }
        // Les mailles sous pression viennent d'être choisies.
        (state.last_step, state.disturbed) = (0.0, false);
        self.state = state;
        Ok(())
    }

    /// Place les corps, prolonge la surface dans eux et choisit les mailles sous
    /// pression.
    fn immerse(&self, state: &mut State) {
        let grid = &self.grid;
        state.immersion = Immersion::new(grid, &self.compute, &state.bodies);
        if !state.bodies.is_empty() {
            let open = open_volumes(grid, &self.compute, &state.bodies);
            let volume = *state
                .volume
                .get_or_insert_with(|| self.free_volume(&state.fraction, &open));
            let inside = hidden(grid, &self.compute, &state.bodies);
            if let Some(warmth) = &mut state.warmth {
                warmth.extend(grid, &state.fraction, &inside);
            }
            if let Some(light) = &mut state.light {
                melt::extend(&mut light.share, grid, &state.fraction, &inside);
            }
            interface::extend(
                grid,
                &self.compute,
                &mut state.fraction,
                &inside,
                self.gravity,
            );
            self.restore_volume(&mut state.fraction, &open, volume);
            state.open = open;
            self.balance_light(state);
            if state.warmth.is_some() {
                let near = state.bodies.iter().flat_map(|body| self.beside(body));
                let near = Vec::from_iter(near.collect::<BTreeSet<usize>>());
                self.balance_heat(state, &near);
            }
        } else {
            state.open.clear();
            if let Some(warmth) = &mut state.warmth {
                warmth.due = None;
            }
        }
        state.pressurized = state.fraction.iter().map(|c| *c > 0.5).collect();
    }

    /// Erreur de volume tolérée par maille et par pas, en parts de maille : `1e-11`
    /// par défaut. La relâcher (`1e-6`) accélère un affichage en direct.
    pub fn with_volume_error(mut self, error: f64) -> Result<Self, FluidError> {
        if !(error > 0.0 && error <= 1e-3) {
            return Err(FluidError::InvalidInput("erreur de volume de 0 à 1e-3"));
        }
        self.volume_error = error;
        Ok(self)
    }

    /// Politique de calcul parallèle ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Avance de `duration` (s), en autant de pas que nécessaire ; rend leur
    /// nombre. En cas d'erreur, l'état est celui du dernier pas réussi.
    pub fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        let compute = self.compute.clone();
        compute.inside(|| self.advance_inside(duration))
    }

    fn advance_inside(&mut self, duration: f64) -> Result<usize, FluidError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(FluidError::InvalidInput("durée strictement positive"));
        }
        if !self.state.bodies.iter().all(Body::is_finite) {
            return Err(FluidError::InvalidInput("corps : valeurs finies"));
        }
        for body in &mut self.state.bodies {
            (body.received, body.warmed) = ([DVec3::ZERO; 2], 0.0);
        }
        if self.state.disturbed {
            self.settle()?;
        }
        let start = self.time;
        let (mut done, mut steps) = (0.0, 0);
        while done < duration {
            let (left, most) = (duration - done, self.next_step());
            let longest = self.longest_step();
            if longest.is_finite() && most < SMALLEST_STEP * longest {
                return Err(FluidError::Diverged);
            }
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

    /// Pesanteur, en m/s².
    pub fn gravity(&self) -> DVec3 {
        self.gravity
    }

    /// Temps simulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Part de liquide de chaque maille, entre 0 et 1. Prolongée dans les corps,
    /// où elle n'a pas de sens.
    pub fn fraction(&self) -> &[f64] {
        &self.state.fraction
    }

    /// Volume total de liquide, en m³, sans la part des mailles prise par les
    /// corps.
    pub fn volume(&self) -> f64 {
        let c = &self.state.fraction;
        let total = if self.state.bodies.is_empty() {
            self.compute.sum(c.len(), |i| c[i])
        } else {
            let open = open_volumes(&self.grid, &self.compute, &self.state.bodies);
            self.free_volume(c, &open)
        };
        self.grid.cell_volume() * total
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
            .map(|i| divergence(&self.grid, &self.state.carrier, i).abs())
            .fold(0.0, f64::max)
    }

    /// Volume de liquide hors des corps, en mailles.
    pub(crate) fn free_volume(&self, fraction: &[f64], open: &[f64]) -> f64 {
        self.compute.sum(fraction.len(), |i| fraction[i] * open[i])
    }

    /// Rend à la surface libre le volume que le bord mobile des corps a créé ou
    /// supprimé : un même relèvement de toutes les mailles qu'elle coupe.
    pub(crate) fn restore_volume(&self, fraction: &mut [f64], open: &[f64], volume: f64) {
        /// Les mailles qui débordent laissent un reste : quelques passages.
        const PASSES: usize = 20;
        let grid = &self.grid;
        for _ in 0..PASSES {
            let missing = volume - self.free_volume(fraction, open);
            if missing.abs() <= 1e-13 * volume {
                return;
            }
            let is_cut = |c: f64| c.min(1.0 - c) > NEGLIGIBLE;
            let mut cut: Vec<bool> = self
                .compute
                .map(fraction.len(), |i| open[i] > 0.5 && is_cut(fraction[i]));
            if !cut.contains(&true) {
                // Surface juste entre deux couches : la suivante se remplit, ou se vide.
                let wet = |i: usize| fraction[i] > 0.5;
                cut = self.compute.map(fraction.len(), |i| {
                    open[i] > 0.5
                        && wet(i) == (missing < 0.0)
                        && (0..3).filter(|&a| !grid.is_invariant(a)).any(|a| {
                            [false, true]
                                .into_iter()
                                .filter_map(|forward| grid.neighbor(i, a, forward))
                                .any(|j| wet(j) != wet(i))
                        })
                });
            }
            let part = |i: usize| if cut[i] { open[i] } else { 0.0 };
            let surface = self.compute.sum(fraction.len(), part);
            if surface == 0.0 {
                return;
            }
            let rise = missing / surface;
            self.compute.for_each_mut(fraction, |i, c| {
                if cut[i] {
                    *c = (*c + rise).clamp(0.0, 1.0);
                }
            });
        }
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
        let rate = self.fastest(&self.state);
        // Le même champ sert à la fin du pas précédent et au début de celui-ci.
        let transport = 2.0 * LARGEST_INFLOW / rate - self.state.last_step;
        // Vise un peu moins, pour que l'accélération pendant le pas passe.
        let margin = 0.8 * LARGEST_INFLOW / rate;
        transport.min(margin).min(self.longest_step())
    }

    /// Plus long pas permis par la pesanteur et la tension de surface, en s ; infini
    /// sans elles.
    fn longest_step(&self) -> f64 {
        // Une vague de la taille d'une maille : ω² ≈ √2 π g / h, stable si
        // ω dt < 2. Une chute depuis le repos reste aussi bornée.
        let fall: f64 = (0..3)
            .filter(|&a| !self.grid.is_invariant(a))
            .map(|a| self.gravity[a].abs() / self.grid.spacing[a])
            .sum();
        // La plus petite ride, en damier : ω² = C σ / (ρ h³), avec C ≤ 8 (n − 1)
        // (n + ½) pour n axes, stable si ω dt < 2 ; ici √2.
        let active = (0..3).filter(|&a| !self.grid.is_invariant(a));
        let (count, finest) = active.fold((0.0, f64::MAX), |(n, h), a| {
            (n + 1.0, h.min(self.grid.spacing[a]))
        });
        let ripple =
            8.0 * (count - 1.0) * (count + 0.5) * self.tension / (self.density * finest.powi(3));
        0.5 / (fall + 0.125 * ripple).sqrt()
    }

    /// État après `dt`, ou `None` si le liquide a trop accéléré pour ce pas.
    fn stepped(&self, dt: f64) -> Result<Option<State>, FluidError> {
        let mut state = self.state.clone();
        self.drift(&mut state, 0.5 * dt, false);
        // Surface et corps sont à mi-pas : ils fixent le domaine de la pression.
        self.immerse(&mut state);
        let system = self.system(&state, dt);
        // Runge-Kutta d'ordre 2 de Shu et Osher, avec projection à chaque étage.
        let start = state.velocity.clone();
        let start_bodies = state.bodies.clone();
        let mut potential: Vec<f64> = state.pressure.iter().map(|p| p * dt).collect();
        let around = self.surroundings(&state);
        for body in &mut state.bodies {
            body.dragged = DVec3::ZERO;
        }
        self.kick(&mut state, &around, dt);
        self.project(&system, &mut state, &mut potential, dt, dt)?;
        let first = potential.clone();
        self.kick(&mut state, &around, dt);
        for (u, start) in state.velocity.iter_mut().zip(&start) {
            self.compute
                .for_each_mut(u, |i, u| *u = 0.5 * (start[i] + *u));
        }
        for (body, start) in state.bodies.iter_mut().zip(&start_bodies) {
            body.velocity = 0.5 * (start.velocity + body.velocity);
            body.angular_velocity = 0.5 * (start.angular_velocity + body.angular_velocity);
        }
        for p in &mut potential {
            *p *= 0.5;
        }
        // Le premier étage compte déjà pour moitié.
        self.project(&system, &mut state, &mut potential, dt, 0.5 * dt)?;
        state.pressure = self
            .compute
            .map(first.len(), |i| (0.5 * first[i] + potential[i]) / dt);
        for (body, [push, turn]) in state
            .bodies
            .iter_mut()
            .zip(system.impulses(&state.pressure))
        {
            body.received[0] += push * dt + 0.5 * body.dragged;
            body.received[1] += turn * dt;
        }
        if let Friction::Resolved(viscosity) = self.friction {
            self.rub(&system, &mut state, viscosity, dt)?;
        }
        state.last_step = dt;
        if state.velocity.iter().flatten().any(|u| !u.is_finite())
            || !state.bodies.iter().all(Body::is_finite)
        {
            return Err(FluidError::Diverged);
        }
        if self.fastest(&state) * dt > LARGEST_INFLOW {
            return Ok(None);
        }
        self.drift(&mut state, 0.5 * dt, true);
        self.separate(&mut state, dt);
        if let Some(warmth) = &mut state.warmth {
            let (bodies, density) = (&mut state.bodies, self.density);
            warmth.conduct(
                &self.grid,
                &self.compute,
                &state.fraction,
                &state.open,
                bodies,
                density,
                dt,
            )?;
            if state.bodies.iter().any(|body| body.melting.is_some()) {
                self.thaw(&mut state);
            }
            if state
                .warmth
                .as_ref()
                .is_some_and(|w| w.heat.boiling.is_some())
            {
                self.boil(&mut state, dt);
            }
        }
        Ok(Some(state))
    }

    /// Frottement visqueux pendant `dt`, puis retour à une divergence nulle. La pression
    /// qu'il demande est reprise du pas précédent et seulement corrigée : un écoulement
    /// établi ne dépend pas du pas.
    fn rub(
        &self,
        system: &Pressure,
        state: &mut State,
        viscosity: f64,
        dt: f64,
    ) -> Result<(), FluidError> {
        let mut potential: Vec<f64> = (state.viscous_pressure.iter().zip(&state.pressurized))
            .map(|(p, full)| if *full { p * dt } else { 0.0 })
            .collect();
        self.press(system, state, &potential, 0.0);
        self.extend(state);
        let mut motion = Motion {
            faces: std::mem::take(&mut state.velocity),
            bodies: (state.bodies.iter())
                .map(|b| [b.velocity, b.angular_velocity])
                .collect(),
        };
        let known = std::array::from_fn(|axis| self.known(state, axis));
        let finest = self.grid.spacing.into_iter().fold(f64::MAX, f64::min);
        let spreads: Vec<f64> = match &state.warmth {
            Some(warmth) => warmth.viscosities(&self.compute, viscosity),
            None => vec![viscosity; self.grid.len()],
        }
        .into_iter()
        .map(|viscosity| viscosity / self.density * dt)
        .collect();
        let received = Viscous::new(
            &self.grid,
            &self.compute,
            &state.fraction,
            &state.immersion,
            &state.bodies,
            &known,
            self.density,
            &spreads,
        )
        .solve(&mut motion, self.volume_error * finest / dt)
        .map_err(|_| FluidError::Diverged)?;
        state.velocity = motion.faces;
        for (body, [velocity, spin]) in state.bodies.iter_mut().zip(motion.bodies) {
            (body.velocity, body.angular_velocity) = (velocity, spin);
        }
        // Pression due au frottement de la correction elle-même (forme rotationnelle).
        let mixed = (state.immersion).mix(&self.grid, &state.bodies, &state.velocity);
        // Vraie pour une viscosité uniforme seulement.
        let uniform = !(state.warmth.as_ref()).is_some_and(Warmth::has_viscosity);
        let deep = |i: usize| {
            uniform
                && state.pressurized[i]
                && (0..3).filter(|&a| !self.grid.is_invariant(a)).all(|a| {
                    [false, true].into_iter().all(|forward| {
                        (self.grid.neighbor(i, a, forward)).is_none_or(|j| state.pressurized[j])
                    })
                })
        };
        let own = (self.compute).map(self.grid.len(), |i| {
            if deep(i) {
                spreads[i] * divergence(&self.grid, &mixed, i)
            } else {
                0.0
            }
        });
        let mut correction = vec![0.0; self.grid.len()];
        self.project(system, state, &mut correction, dt, 0.0)?;
        for (p, more) in potential.iter_mut().zip(&correction) {
            *p += more;
        }
        state.viscous_pressure = potential.iter().map(|p| p / dt).collect();
        for (p, more) in state.pressure.iter_mut().zip(&state.viscous_pressure) {
            *p += more;
        }
        let pushes = system.impulses(&potential);
        for (p, own) in state.viscous_pressure.iter_mut().zip(own) {
            *p -= own / dt;
        }
        for ((body, rubbed), pushed) in state.bodies.iter_mut().zip(received).zip(pushes) {
            for k in 0..2 {
                body.received[k] += rubbed[k] + pushed[k];
            }
        }
        Ok(())
    }

    /// Déplace la surface et les corps.
    fn drift(&self, state: &mut State, dt: f64, reversed: bool) {
        transport(
            &self.grid,
            &self.compute,
            &mut state.fraction,
            match (&mut state.warmth, &mut state.light) {
                (Some(warmth), _) => Some(&mut warmth.energy),
                (_, Some(light)) => Some(&mut light.share),
                _ => None,
            },
            &state.carrier,
            &state.pressurized,
            dt,
            reversed,
        );
        // Les bornes sont tenues aux arrondis près.
        for c in &mut state.fraction {
            *c = c.clamp(0.0, 1.0);
        }
        for body in &mut state.bodies {
            body.drift(dt);
        }
    }

    fn system(&self, state: &State, dt: f64) -> Pressure {
        Pressure::new(
            &self.grid,
            &self.compute,
            &state.fraction,
            &state.pressurized,
            self.density,
            &state.immersion,
            &state.bodies,
            self.pulled(state, dt),
        )
    }

    /// Tension de surface, pour la forme que la surface aura un peu plus tard
    /// ([`LEAD`]).
    fn pulled(&self, state: &State, dt: f64) -> Tension {
        if self.tension == 0.0 {
            return Tension::default();
        }
        let mut ahead = state.fraction.clone();
        if dt > 0.0 {
            transport(
                &self.grid,
                &self.compute,
                &mut ahead,
                None,
                &state.carrier,
                &state.pressurized,
                LEAD * dt,
                false,
            );
            for c in &mut ahead {
                *c = c.clamp(0.0, 1.0);
            }
        }
        Tension {
            strength: self.tension / self.density,
            curvature: curvature(&self.grid, &self.compute, &ahead, &state.pressurized),
        }
    }
    fn fluid(&self) -> Option<Fluid> {
        match self.friction {
            Friction::Drag(viscosity) => Some(Fluid {
                density: Density(self.density),
                viscosity: DynamicViscosity(viscosity),
            }),
            _ => None,
        }
    }

    /// Le liquide autour de chaque corps ; vide sans traînée.
    fn surroundings(&self, state: &State) -> Vec<Surroundings> {
        if self.fluid().is_none() {
            return Vec::new();
        }
        let around = |body| {
            Surroundings::new(
                &self.grid,
                &self.compute,
                body,
                &state.immersion,
                &state.fraction,
            )
        };
        state.bodies.iter().map(around).collect()
    }

    /// Plus grand débit par maille, pour le transport de la surface et pour celui
    /// de la vitesse.
    fn fastest(&self, state: &State) -> f64 {
        let carried = self.largest_inflow(&state.carrier);
        if state.bodies.is_empty() {
            carried
        } else {
            carried.max(self.largest_inflow(&state.velocity))
        }
    }

    /// Ajoute à la vitesse l'effet de l'advection et de la pesanteur, là où du
    /// liquide touche la face.
    fn kick(&self, state: &mut State, around: &[Surroundings], dt: f64) {
        let grid = &self.grid;
        let (u, c) = (&state.velocity, &state.fraction);
        let light = match (&state.warmth, &state.light) {
            (Some(warmth), _) => warmth.lightness(&self.compute, grid.cell_volume()),
            (_, light) => light.as_ref().map(Light::lightness),
        };
        let weight = |i: usize, j: usize| {
            let Some(light) = &light else { return 1.0 };
            1.0 - (c[i] * light[i] + c[j] * light[j]) / (c[i] + c[j])
        };
        let kicked: Faces = std::array::from_fn(|axis| {
            self.compute.map_from(HEAVY, grid.len(), |i| {
                let before = grid.previous(i, axis, grid.coordinates(i)[axis]);
                match before {
                    Some(j) if c[i].max(c[j]) > NEGLIGIBLE => {
                        u[axis][i]
                            + dt * (self.gravity[axis] * weight(i, j) - self.advection(u, axis, i))
                    }
                    _ => u[axis][i],
                }
            })
        });
        let before = std::mem::replace(&mut state.velocity, kicked);
        // La traînée se lit sur l'état de départ, comme le reste.
        for (body, around) in state.bodies.iter_mut().zip(around) {
            if let Some(fluid) = self.fluid() {
                let mass = self.density * grid.cell_volume();
                around.drag(body, &before, &mut state.velocity, &fluid, mass, dt);
            }
        }
        for body in &mut state.bodies {
            body.kick(self.gravity, dt);
        }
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

    /// Pousse le liquide et les corps par la pression de `potential` (pression fois
    /// durée, divisée par la masse volumique), et par la tension de surface pendant
    /// `pull`.
    fn press(&self, system: &Pressure, state: &mut State, potential: &[f64], pull: f64) {
        let grid = &self.grid;
        let (c, full) = (&state.fraction, &state.pressurized);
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
                        let part = surface_distance(grid, c, [j, i], axis, true);
                        (pull * system.tension().between(j, i, part) - potential[j]) / (h * part)
                    }
                    (false, true) => {
                        let part = surface_distance(grid, c, [i, j], axis, false);
                        (potential[i] - pull * system.tension().between(i, j, part)) / (h * part)
                    }
                    (false, false) => 0.0,
                };
            });
        }
        for (body, impulse) in state.bodies.iter_mut().zip(system.impulses(potential)) {
            body.push(impulse);
        }
    }

    /// Rend la divergence nulle dans les mailles sous pression, puis prolonge la
    /// vitesse hors d'elles. `potential` part d'une estimation. La tension de surface agit
    /// pendant `pull`.
    fn project(
        &self,
        system: &Pressure,
        state: &mut State,
        potential: &mut [f64],
        dt: f64,
        pull: f64,
    ) -> Result<(), FluidError> {
        let grid = &self.grid;
        let mixed = state.immersion.mix(grid, &state.bodies, &state.velocity);
        let mut source = self
            .compute
            .map(grid.len(), |i| -divergence(grid, &mixed, i));
        system.pull(&mut source, pull);
        system
            .solve(&self.compute, &source, potential, self.volume_error / dt)
            .map_err(|_| FluidError::Diverged)?;
        self.press(system, state, potential, pull);
        if state.bodies.is_empty() {
            self.extend(state);
            state.carrier.clone_from(&state.velocity);
            return Ok(());
        }
        // Le transport suit les débits qui viennent d'être équilibrés.
        let mut balanced = state.velocity.clone();
        self.extend(state);
        let (full, immersion) = (&state.pressurized, &state.immersion);
        for (axis, balanced) in balanced.iter_mut().enumerate() {
            let extended = &state.velocity[axis];
            self.compute.for_each_mut(balanced, |i, u| {
                let before = grid.previous(i, axis, grid.coordinates(i)[axis]);
                if !before.is_some_and(|j| full[i] || full[j]) {
                    *u = extended[i];
                }
            });
        }
        state.carrier = immersion.mix(grid, &state.bodies, &balanced);
        Ok(())
    }

    /// Faces dont la vitesse vient de la pression ; [`Self::extend`] donne les autres.
    fn known(&self, state: &State, axis: usize) -> Vec<bool> {
        let (grid, full, immersion) = (&self.grid, &state.pressurized, &state.immersion);
        self.compute.map(grid.len(), |i| {
            let open = immersion.open(axis, i);
            let before = grid.previous(i, axis, grid.coordinates(i)[axis]);
            before.is_some_and(|j| {
                if full[i] && full[j] {
                    open > SLIT || (open > 0.0 && immersion.beside(grid, axis, i).next().is_some())
                } else {
                    (full[i] || full[j]) && open > 0.5
                }
            })
        })
    }

    /// Donne une vitesse aux faces voisines du liquide. Une maille moins qu'à moitié
    /// pleine et isolée n'a pas de pression : elle suit sa chute libre.
    ///
    /// Sous l'eau, seule une face presque fermée ([`SLIT`]) et pincée entre deux corps,
    /// ou contre une paroi, prend la vitesse de ses voisines : l'eau chassée y va trop
    /// vite pour la grille. Une fente qui longe un corps en eau ouverte garde la sienne,
    /// dans la limite de [`FASTEST_SLIT`] fois celle des faces libres voisines ou du corps le plus
    /// rapide.
    ///
    /// Entre l'eau et l'air, une face surtout couverte par un corps est une fente :
    /// gardée d'un pas à l'autre, la vitesse du filet qui la traverse s'emballe.
    /// Elle prend celle du liquide voisin. Le faire aussi sous l'eau amortirait le
    /// corps à chaque pas, d'autant plus que les pas sont courts.
    fn extend(&self, state: &mut State) {
        let grid = &self.grid;
        let known = std::array::from_fn::<_, 3, _>(|axis| self.known(state, axis));
        let c = &state.fraction;
        let immersion = &state.immersion;
        let speeds = state.bodies.iter().map(|b| b.velocity.length());
        let quickest = speeds.fold(0.0, f64::max);
        // Un axe par fil : chacun enchaîne des boucles trop courtes pour être réparties.
        let axes = if grid.len() < HEAVY { usize::MAX } else { 2 };
        let extended = self.compute.map_from(axes, 3, |axis| {
            let (mut values, mut known) = (state.velocity[axis].clone(), known[axis].clone());
            let u = &mut values;
            let before = |i: usize| grid.previous(i, axis, grid.coordinates(i)[axis]);
            if !state.bodies.is_empty() {
                let most = self.compute.map(u.len(), |i| {
                    let open = immersion.open(axis, i);
                    (known[i] && open > 0.0 && open <= SLIT).then(|| {
                        // Une voisine prolongée peut n'être que la copie de la fente.
                        let beside = immersion.beside(grid, axis, i).filter(|&j| known[j]);
                        FASTEST_SLIT * beside.fold(quickest, |m, j| m.max(u[j].abs()))
                    })
                });
                self.compute.for_each_mut(u, |i, u| {
                    if let Some(most) = most[i] {
                        *u = u.clamp(-most, most);
                    }
                });
            }
            self.spread(axis, u, &mut known, 2, |i| immersion.open(axis, i) > 0.5);
            // Une face vers laquelle aucun liquide ne va n'a pas de vitesse propre.
            for i in 0..u.len() {
                let donor = if u[i] > 0.0 { before(i) } else { Some(i) };
                known[i] |= immersion.open(axis, i) > 0.5
                    && before(i).is_some()
                    && donor.is_some_and(|j| c[j] > NEGLIGIBLE);
            }
            self.spread(axis, u, &mut known, LAYERS, |_| false);
            for (u, known) in u.iter_mut().zip(known) {
                if !known {
                    *u = 0.0;
                }
            }
            values
        });
        for (u, extended) in state.velocity.iter_mut().zip(extended) {
            *u = extended;
        }
    }

    /// Prolonge `u` de `layers` couches de faces, par moyenne des voisines connues, ou
    /// en suivant leur pente là où les faces en jeu sont toutes `linear`. Près de corps,
    /// la pente ne donne jamais plus que la vitesse de ces voisines : relu par
    /// l'advection, l'excès s'amplifierait de pas en pas.
    fn spread(
        &self,
        axis: usize,
        u: &mut [f64],
        known: &mut [bool],
        layers: usize,
        linear: impl Fn(usize) -> bool + Sync + Send,
    ) {
        let grid = &self.grid;
        let limited = !self.state.bodies.is_empty();
        let mut candidates: Vec<usize> = (0..u.len()).filter(|&i| !known[i]).collect();
        for _ in 0..layers {
            let (values, sources) = (&*u, &*known);
            let found = self.compute.map(candidates.len(), |k| {
                let i = candidates[k];
                let at = grid.coordinates(i);
                if grid.is_wall_face(axis, at[axis]) {
                    return None;
                }
                let (mut sum, mut count) = (0.0, 0.0);
                for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
                    for forward in [false, true] {
                        let source = |i| grid.neighbor(i, b, forward).filter(|&j| sources[j]);
                        let Some(j) = source(i) else { continue };
                        // Droite passant par les deux faces suivantes.
                        let far = if linear(i) && linear(j) {
                            source(j).filter(|&k| linear(k))
                        } else {
                            None
                        };
                        sum += far.map_or(values[j], |k| {
                            let straight = 2.0 * values[j] - values[k];
                            let most = values[j].abs().max(values[k].abs());
                            if limited {
                                straight.clamp(-most, most)
                            } else {
                                straight
                            }
                        });
                        count += 1.0;
                    }
                }
                (count > 0.0).then(|| sum / count)
            });
            let mut reached = Vec::new();
            for (&i, value) in candidates.iter().zip(found) {
                if let Some(value) = value {
                    (u[i], known[i]) = (value, true);
                    reached.push(i);
                }
            }
            // La couche suivante touche forcément celle-ci.
            candidates.clear();
            for i in reached {
                for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
                    for forward in [false, true] {
                        candidates.extend(grid.neighbor(i, b, forward).filter(|&j| !known[j]));
                    }
                }
            }
            candidates.sort_unstable();
            candidates.dedup();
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
