//! Pas d'un écoulement qui contient des corps, ou d'un gaz qui se dilate. Voir
//! `.agents/knowledge/physics/fluid-dynamics/air-and-bodies.md`.

use engine_core::{DQuat, DVec3};

use crate::{
    Body, Boundary, Flow, FluidError, ThermalWall,
    conjugate::Reaction,
    flow::{Faces, STAGES, divergence},
    heat::Warmth,
    obstacle::Obstacle,
    subgrid::{friction, shear_all},
    weighted::Weighted,
};

/// Mailles à partir desquelles une boucle se partage entre les fils : chacune demande bien
/// plus de travail que ce que suppose le seuil ordinaire.
pub(crate) const HEAVY: usize = 512;
/// Part du pas que porte la pression de chaque étage de [`STAGES`].
const SHARES: [f64; 3] = [1.0, 0.25, 2.0 / 3.0];

/// Part du pas permis qu'utilise [`Flow::advance`] : la vitesse change en route.
const MARGIN: f64 = 0.8;

/// Part libre sous laquelle une face couverte par un corps est une fente, dont l'air suit
/// le corps.
const SLIT: f64 = 0.1;

/// Vitesse d'une face couverte, relative au corps, par rapport à celle de l'air libre
/// voisin. Contre une boule, l'air va une fois et demie plus vite qu'au loin.
const FASTEST_SLIT: f64 = 2.0;

#[derive(Debug, Clone, Default)]
pub(crate) struct Mixed {
    obstacle: Obstacle,
    /// Place des corps pour laquelle `obstacle` est juste.
    placed: Vec<(DVec3, DQuat)>,
    /// Pression du dernier pas, en Pa.
    potential: Vec<f64>,
    /// Vitesse moyenne du fluide et des corps autour de chaque face.
    carrier: Faces,
    /// Sa divergence voulue : la dilatation du gaz, en 1/s.
    swelling: Vec<f64>,
    /// Part de `swelling` due au gaz qui sort par l'air frais ; vide : aucune.
    vent: Vec<f64>,
}

/// Le milieu à un étage du pas : tout ce que lisent les dérivées.
struct Medium {
    /// Vitesse du fluide, et des corps là où ils couvrent le centre des faces.
    velocity: Faces,
    /// Masse volumique des mailles (kg/m³) ; vide si elle est uniforme.
    density: Vec<f64>,
    /// Viscosité dynamique des mailles d'un gaz, tourbillons compris ; vide sinon.
    viscosity: Vec<f64>,
    shears: [Vec<f64>; 3],
    /// Viscosité dynamique des tourbillons ; vide sans modèle.
    eddies: Vec<f64>,
}

/// Chaleur reçue pendant un étage.
struct Heating {
    /// Par maille, en W/m³.
    power: Vec<f64>,
    /// Montée de la pression du gaz, en Pa/s.
    rise: f64,
    /// Dilatation des mailles, en 1/s.
    swelling: Vec<f64>,
    /// Volume du combustible ajouté, et du gaz qui sort par l'air frais (1/s) ; vides sans
    /// eux.
    added: Vec<f64>,
    vent: Vec<f64>,
}

impl Heating {
    /// Divergence de la vitesse qui en résulte.
    fn divergence(&self) -> Vec<f64> {
        let mut sum = self.swelling.clone();
        for part in [&self.added, &self.vent] {
            for (sum, part) in sum.iter_mut().zip(part) {
                *sum += part;
            }
        }
        sum
    }
}

impl Flow {
    pub(crate) fn is_mixed(&self) -> bool {
        !self.bodies.is_empty() || self.is_gas()
    }

    fn is_gas(&self) -> bool {
        self.warmth.as_ref().is_some_and(|w| w.heat.is_gas())
    }

    /// Plonge un corps, plus lourd ou plus léger que le fluide ; rend son rang. Le fluide
    /// adhère à lui, le pousse, le freine et échange sa chaleur ([`Body::with_heat`]). Le
    /// corps reçoit aussi l'accélération de volume. Demande un fluide visqueux. Sur un axe
    /// périodique, le corps ne doit pas dépasser du bord.
    pub fn add_body(&mut self, body: Body) -> Result<usize, FluidError> {
        if self.slips() {
            return Err(FluidError::InvalidInput(
                "corps : fluide de viscosité strictement positive",
            ));
        }
        self.bodies.push(body);
        self.mixed.placed.clear();
        Ok(self.bodies.len() - 1)
    }

    /// Retire un corps ; les suivants reculent d'un rang. Le fluide prend sa place.
    pub fn remove_body(&mut self, rank: usize) -> Body {
        let body = self.bodies.remove(rank);
        self.mixed.placed.clear();
        body
    }

    /// Les corps, dans l'ordre d'ajout.
    pub fn bodies(&self) -> &[Body] {
        &self.bodies
    }

    /// Les corps, pour changer leur charge ou leur mouvement.
    pub fn bodies_mut(&mut self) -> &mut [Body] {
        &mut self.bodies
    }

    /// Accélération de volume, en m/s².
    pub fn acceleration(&self) -> DVec3 {
        self.acceleration
    }

    /// Souffle sur le fluide avec la force `force(x)` par unité de volume (N/m³), jusqu'au
    /// prochain appel : un ventilateur.
    pub fn set_force(&mut self, force: impl Fn(DVec3) -> DVec3) -> Result<(), FluidError> {
        let grid = &self.links;
        let blow: Faces = std::array::from_fn(|axis| {
            (0..grid.len())
                .map(|i| force(grid.face_center(axis, i))[axis])
                .collect()
        });
        if blow.iter().flatten().any(|f| !f.is_finite()) {
            return Err(FluidError::InvalidInput("force finie"));
        }
        self.blow = Some(blow);
        Ok(())
    }

    /// Pression d'un gaz dilatable (Pa), la même partout ; `None` sans [`crate::Heat::as_gas`].
    pub fn gas_pressure(&self) -> Option<f64> {
        (self.warmth.as_ref())
            .filter(|w| w.heat.is_gas())
            .map(|w| w.pressure)
    }

    /// Débit qui peut manquer à une maille pendant un pas, en parts de maille : `1e-11`
    /// par défaut. Le relâcher (`1e-5`) accélère un affichage en direct. Sans effet sans
    /// corps ni gaz dilatable : la pression y est exacte.
    pub fn with_volume_error(mut self, error: f64) -> Result<Self, FluidError> {
        if !(error > 0.0 && error <= 1e-3) {
            return Err(FluidError::InvalidInput("erreur de volume de 0 à 1e-3"));
        }
        self.volume_error = error;
        Ok(self)
    }

    /// Avance de `duration` (s), en autant de pas que nécessaire ; rend leur nombre. En
    /// cas d'erreur, l'état est celui du dernier pas réussi.
    pub fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(FluidError::InvalidInput("durée strictement positive"));
        }
        for body in &mut self.bodies {
            (body.received, body.warmed) = ([DVec3::ZERO; 2], 0.0);
        }
        let compute = self.compute.clone();
        compute.inside(|| {
            let start = self.time;
            let (mut done, mut steps) = (0.0, 0);
            while done < duration {
                let most = (MARGIN * self.max_time_step()).min(self.start_step());
                let left = duration - done;
                if most < 1e-9 * duration || most.is_nan() {
                    return Err(FluidError::Diverged);
                }
                // Les deux derniers pas se partagent le reste : aucun n'est minuscule.
                let step = if left <= most {
                    left
                } else {
                    most.min(0.5 * left)
                };
                self.step(step)?;
                steps += 1;
                done = if left <= most { duration } else { done + step };
                self.time = start + done;
            }
            Ok(steps)
        })
    }

    /// Pas (s) pendant lequel les forces ne font pas traverser une demi-maille à un fluide
    /// au repos, dont la vitesse n'annonce rien.
    fn start_step(&self) -> f64 {
        let grid = &self.links;
        let finest = (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .map(|a| grid.spacing[a])
            .fold(f64::MAX, f64::min);
        let gravity = self.acceleration.length();
        // Entre des parois, la pression porte le fluide : seul l'écart de poids compte.
        let carried = (0..3).all(|a| self.acceleration[a] == 0.0 || !grid.is_periodic(a));
        let mut force = if carried && self.bodies.is_empty() {
            0.0
        } else {
            gravity
        };
        let mut heating = 0.0;
        if let Some(w) = &self.warmth {
            let share = |t: f64| {
                if w.heat.is_gas() {
                    (t / w.heat.reference() - 1.0).abs()
                } else {
                    (w.heat.expansion() * (t - w.heat.reference())).abs()
                }
            };
            force += gravity * w.temperature.iter().map(|t| share(*t)).fold(0.0, f64::max);
            let expansion = if w.heat.is_gas() {
                1.0 / w.heat.reference()
            } else {
                w.heat.expansion().abs()
            };
            heating = gravity * expansion * w.hottest_source();
        }
        if let Some(blow) = &self.blow {
            let most = blow.iter().flatten().fold(0.0, |m: f64, f| m.max(f.abs()));
            force += most / self.fluid.density();
        }
        let step = (finest / force).sqrt().min((3.0 * finest / heating).cbrt());
        match (&self.burning, &self.warmth) {
            (Some(burning), Some(warmth)) => {
                let size = self.grid.cell_volume().cbrt();
                step.min(burning.longest_step(warmth, self.fluid.density(), gravity, size))
            }
            _ => step,
        }
    }

    pub(crate) fn max_mixed_step(&self) -> f64 {
        let grid = &self.links;
        let active: Vec<usize> = (0..3).filter(|&a| !grid.is_invariant(a)).collect();
        let sharpness: f64 = (active.iter())
            .map(|&a| 4.0 / (grid.spacing[a] * grid.spacing[a]))
            .sum();
        // Débit qui traverse une maille, en mailles par seconde. Les parois et les corps
        // comptent partout : le fluide approche leur vitesse sans que l'état la montre.
        let immersion = &self.mixed.obstacle.immersion;
        let speed = |axis: usize, i: usize| {
            // Dans une fente contre un corps, c'est le débit qui compte : une part infime
            // de face peut avoir une vitesse énorme.
            let open = immersion.open(axis, i);
            self.velocity[axis][i].abs() * if open > 0.5 { 1.0 } else { open }
        };
        let crossing = self.compute.map_from(HEAVY, grid.len(), |i| {
            (active.iter())
                .map(|&a| {
                    let after = grid.neighbor(i, a, true).map_or(0.0, |j| speed(a, j));
                    speed(a, i).max(after) / grid.spacing[a]
                })
                .sum::<f64>()
        });
        let solids: f64 = (active.iter())
            .map(|&a| {
                let walls = grid.boundaries.iter().map(|b| match b {
                    Boundary::Periodic => 0.0,
                    Boundary::Walls { low, high } => low[a].abs().max(high[a].abs()),
                });
                let bodies = (self.bodies.iter())
                    .map(|b| b.velocity[a].abs() + b.angular_velocity.length() * b.extent());
                walls.chain(bodies).fold(0.0, f64::max) / grid.spacing[a]
            })
            .sum();
        let advection = crossing.iter().copied().fold(solids, f64::max);
        let nominal = self.fluid.density();
        // Viscosité cinématique et diffusivité thermique les plus grandes, et pulsation des
        // ondes internes.
        let (mut nu, mut kappa, mut waves) = (self.fluid.kinematic_viscosity(), 0.0, 0.0);
        if let Some(warmth) = &self.warmth {
            let gas = warmth.heat.is_gas();
            let (mut thin, mut coldest) = (1.0f64, f64::MAX);
            for &t in &warmth.temperature {
                let t = if gas { t.max(f64::MIN_POSITIVE) } else { t };
                thin = thin.max(warmth.heat.scale(t) * nominal / warmth.density(t, nominal));
                coldest = coldest.min(t);
            }
            // `∇·(2 μ S)` freine au plus deux fois plus que `μ ∇²u`.
            nu *= if gas { 2.0 * thin } else { 1.0 };
            kappa = warmth.diffusivity() * thin;
            let expansion = if gas {
                1.0 / coldest
            } else {
                warmth.heat.expansion().abs()
            };
            waves = (self.acceleration.length() * expansion * warmth.steepest(grid)).sqrt();
        }
        if let Some(subgrid) = &self.subgrid {
            nu += 2.0 * subgrid.most();
            kappa += subgrid.most() / subgrid.prandtl;
        }
        let friction = sharpness * nu.max(kappa);
        let step = 3f64.sqrt() / f64::hypot(advection + waves, friction);
        if self.warmth.as_ref().is_some_and(Warmth::is_bounded) {
            step.min(1.0 / self.emptying(&crossing, solids, &active))
        } else {
            step
        }
    }

    /// Plus grande part d'une maille que le transport borné et la diffusion renouvellent par
    /// seconde. `crossing` : débit de chaque maille, au moins `solids`. Courant et diffusion
    /// s'ajoutent là où ils sont, pas leurs maximums.
    fn emptying(&self, crossing: &[f64], solids: f64, active: &[usize]) -> f64 {
        let Some(warmth) = &self.warmth else {
            return 0.0;
        };
        let (grid, n, nominal) = (&self.links, self.grid.len(), self.fluid.density());
        // Conductivité massique `ρ D` et masse volumique.
        let own = self.compute.map_from(HEAVY, n, |i| {
            let t = warmth.temperature[i];
            let density = warmth.density(t, nominal);
            let stirred = (self.subgrid.as_ref()).map_or(0.0, |s| s.viscosity[i] / s.prandtl);
            let calm = warmth.conductivity(t) / warmth.heat.capacity();
            (calm + stirred * density, density)
        });
        let rates = self.compute.map_from(HEAVY, n, |i| {
            let (here, density) = own[i];
            let spread: f64 = (active.iter())
                .map(|&a| {
                    let around: f64 = [false, true]
                        .into_iter()
                        .filter_map(|high| grid.neighbor(i, a, high))
                        .map(|j| 0.5 * (here + own[j].0))
                        .sum();
                    around / (grid.spacing[a] * grid.spacing[a])
                })
                .sum();
            2.0 * crossing[i].max(solids) + spread / density
        });
        rates.into_iter().fold(f64::MIN_POSITIVE, f64::max)
    }

    /// Masse volumique autour d'une face basse qui n'est pas une paroi.
    fn face_density(&self, density: &[f64], axis: usize, i: usize) -> f64 {
        if density.is_empty() {
            return self.fluid.density();
        }
        let behind = self.links.neighbor(i, axis, false).unwrap_or(i);
        0.5 * (density[i] + density[behind])
    }

    fn densities(&self, warmth: Option<&Warmth>) -> Vec<f64> {
        match warmth {
            Some(w) if w.heat.is_gas() => (self.compute).map_from(HEAVY, self.grid.len(), |i| {
                w.density(w.stage[i], self.fluid.density())
            }),
            _ => Vec::new(),
        }
    }

    /// `warmth.stage` a déjà la température des corps qui en ont une.
    fn medium(&mut self, warmth: Option<&Warmth>, bodies: &[Body], obstacle: &Obstacle) -> Medium {
        let mut velocity = self.stage.clone();
        for (body, faces) in bodies.iter().zip(&obstacle.faces) {
            for (axis, contact) in faces.iter().enumerate() {
                for &i in &contact.covers {
                    velocity[axis][i] = body.speed_at(self.grid.face_center(axis, i), axis);
                }
            }
        }
        let density = self.densities(warmth);
        let (n, slip, nominal) = (self.grid.len(), self.slips(), self.fluid.density());
        let mut eddies = Vec::new();
        let mut shears = [Vec::new(), Vec::new(), Vec::new()];
        if let Some(subgrid) = &mut self.subgrid {
            subgrid.update(&self.compute, &self.links, &velocity, slip);
            // Contre un corps comme contre une paroi, les tourbillons s'éteignent.
            for (i, nu) in subgrid.viscosity.iter_mut().enumerate() {
                if obstacle.open(i) < 1.0 {
                    *nu = 0.0;
                }
            }
            eddies = self.compute.map_from(HEAVY, n, |i| {
                subgrid.viscosity[i] * density.get(i).copied().unwrap_or(nominal)
            });
            shears.clone_from(&subgrid.shears);
        }
        let mut viscosity = Vec::new();
        if let Some(warmth) = warmth.filter(|w| w.heat.is_gas()) {
            if eddies.is_empty() {
                shear_all(&self.compute, &self.links, &velocity, slip, &mut shears);
            }
            viscosity = self.compute.map_from(HEAVY, n, |i| {
                self.fluid.viscosity() * warmth.heat.scale(warmth.stage[i])
                    + eddies.get(i).copied().unwrap_or(0.0)
            });
        }
        Medium {
            velocity,
            density,
            viscosity,
            shears,
            eddies,
        }
    }

    /// Frottement par unité de volume (N/m³), à la face basse de la maille `i`.
    fn rubbing(&self, medium: &Medium, warmth: Option<&Warmth>, a: usize, i: usize) -> f64 {
        let (grid, u) = (&self.links, &medium.velocity);
        let Some(behind) = grid.neighbor(i, a, false) else {
            return 0.0;
        };
        let (mu, slip) = (self.fluid.viscosity(), self.slips());
        if let Some(warmth) = warmth.filter(|w| w.heat.is_gas()) {
            let wall = |b: usize, high: bool| {
                let t = match warmth.heat.walls[b][usize::from(high)] {
                    ThermalWall::Temperature(t) => t,
                    _ => 0.5 * (warmth.stage[i] + warmth.stage[behind]),
                };
                mu * warmth.heat.scale(t)
            };
            let shears = &medium.shears;
            return friction(grid, &medium.viscosity, shears, u, slip, a, i, wall);
        }
        let mut sum = 0.0;
        for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
            let [before, after] = self.sides(u, a, b, i);
            sum += mu * (after - 2.0 * u[a][i] + before) / (grid.spacing[b] * grid.spacing[b]);
        }
        if !medium.eddies.is_empty() {
            let (mu, shears) = (&medium.eddies, &medium.shears);
            sum += friction(grid, mu, shears, u, slip, a, i, |_, _| 0.0);
        }
        sum
    }

    /// Composante `a` de part et d'autre de la face `i`, le long de `b`.
    fn sides(&self, u: &Faces, a: usize, b: usize, i: usize) -> [f64; 2] {
        let grid = &self.links;
        let here = u[a][i];
        // Derrière une paroi : la valeur qui place la vitesse de la paroi à mi-distance.
        let (low, high) = match grid.boundaries[b] {
            _ if a == b => (0.0, 0.0),
            Boundary::Walls { low, high } if !self.slips() => {
                (2.0 * low[a] - here, 2.0 * high[a] - here)
            }
            _ => (here, here),
        };
        [
            grid.neighbor(i, b, false).map_or(low, |j| u[a][j]),
            grid.neighbor(i, b, true).map_or(high, |j| u[a][j]),
        ]
    }

    /// Dérivée de la vitesse sans frottement ni pression (m/s²), à une face qui n'est
    /// pas une paroi. Forme `u·∇u` : la vitesse peut avoir une divergence.
    fn pull(
        &self,
        medium: &Medium,
        warmth: Option<&Warmth>,
        carrier: &Faces,
        a: usize,
        i: usize,
    ) -> f64 {
        let grid = &self.links;
        let Some(behind) = grid.neighbor(i, a, false) else {
            return 0.0;
        };
        let u = &medium.velocity;
        let mut rate = self.acceleration[a];
        if let Some(w) = warmth.filter(|w| !w.heat.is_gas()) {
            rate -= self.acceleration[a] * w.lift(&w.stage, i, behind);
        }
        if let Some(blow) = &self.blow {
            rate += blow[a][i] / self.face_density(&medium.density, a, i);
        }
        for b in (0..3).filter(|&b| !grid.is_invariant(b)) {
            let [before, after] = self.sides(u, a, b, i);
            let through = |face: Option<usize>| {
                face.map_or(0.0, |j| {
                    let corner = grid.neighbor(j, a, false).unwrap_or(j);
                    0.5 * (carrier[b][j] + carrier[b][corner])
                })
            };
            let next = grid.neighbor(i, b, true);
            let (outgoing, incoming) = if a == b {
                (
                    0.5 * (carrier[a][i] + next.map_or(0.0, |j| carrier[a][j])),
                    0.5 * (carrier[a][i] + carrier[a][behind]),
                )
            } else {
                let low = grid.neighbor(i, b, false).map(|_| i);
                (through(next), through(low))
            };
            let here = u[a][i];
            rate -=
                0.5 * (outgoing * (after - here) + incoming * (here - before)) / grid.spacing[b];
        }
        rate
    }

    /// Chaleur reçue par chaque maille (W/m³), lien avec les corps compris.
    fn powers(&self, warmth: &Warmth, medium: &Medium, bodies: &[Body], o: &Obstacle) -> Vec<f64> {
        let t = &warmth.stage;
        let prandtl = self.subgrid.as_ref().map_or(1.0, |s| s.prandtl);
        let eddies = (!medium.eddies.is_empty()).then_some((&medium.eddies[..], prandtl));
        let passes = |axis, i| o.passes(axis, i);
        let mut power = (self.compute).map_from(HEAVY, self.grid.len(), |i| {
            warmth.power(&self.links, t, eddies, passes, i)
        });
        for (body, contact) in bodies.iter().zip(&o.cells) {
            for &(i, tie) in &contact.ties {
                let film = 0.5 * (t[i] + body.temperature);
                power[i] += warmth.conductivity(film) * tie * (body.temperature - t[i]);
            }
        }
        if let Some(burning) = &self.burning {
            for (power, fire) in power.iter_mut().zip(&burning.power) {
                *power += fire;
            }
        }
        power
    }

    /// Ce que la chaleur `power` et le combustible ajouté font au gaz : montée de la pression
    /// d'une boîte fermée, qui garde nul le débit total, ou sortie par l'air frais.
    fn swell(&self, warmth: &Warmth, power: Vec<f64>, o: &Obstacle) -> Heating {
        let n = power.len();
        let mut heating = Heating {
            power,
            rise: 0.0,
            swelling: vec![0.0; n],
            added: Vec::new(),
            vent: Vec::new(),
        };
        if !warmth.heat.is_gas() {
            return heating;
        }
        let mut free: Vec<bool> = vec![true; n];
        for contact in &o.cells {
            for &i in &contact.covers {
                free[i] = false;
            }
        }
        // Une maille dont le centre est libre compte pour une maille de gaz, une autre pour
        // un solide : le même choix que pour l'énergie.
        let over = |value: &(dyn Fn(usize) -> f64 + Sync)| {
            self.compute
                .sum(n, |i| if free[i] { value(i) } else { 0.0 })
        };
        let power = &heating.power;
        let stiffness = warmth.stiffness();
        let nominal = self.fluid.density();
        if let Some(burning) = self.burning.as_ref().filter(|b| !b.supply.is_empty()) {
            heating.added = self.compute.map_from(HEAVY, n, |i| {
                if free[i] {
                    burning.supply[i] / warmth.density(warmth.stage[i], nominal)
                } else {
                    0.0
                }
            });
        }
        let added = over(&|i| heating.added.get(i).copied().unwrap_or(0.0));
        let grown = stiffness * over(&|i| power[i]) + warmth.pressure * added;
        let renewed = if self.renewal.is_empty() {
            0.0
        } else {
            over(&|i| self.renewal[i])
        };
        // Air frais tout entier caché par des corps : la boîte est fermée.
        let rise = if renewed > 0.0 {
            0.0
        } else {
            grown / (over(&|_| 1.0) * (1.0 - stiffness))
        };
        let swelling = self.compute.map_from(HEAVY, n, |i| {
            if free[i] {
                (stiffness * (power[i] + rise) - rise) / warmth.pressure
            } else {
                0.0
            }
        });
        if renewed > 0.0 {
            let out = grown / (warmth.pressure * renewed);
            heating.vent = self
                .compute
                .map(n, |i| if free[i] { -out * self.renewal[i] } else { 0.0 });
        }
        (heating.rise, heating.swelling) = (rise, swelling);
        heating
    }

    /// Fait brûler le gaz pendant `dt`, avant le reste du pas.
    fn burn(&mut self, warmth: &Warmth, dt: f64) {
        let Some(mut burning) = self.burning.take() else {
            return;
        };
        let nominal = self.fluid.density();
        let density = (self.compute).map_from(HEAVY, self.grid.len(), |i| {
            warmth.density(warmth.temperature[i], nominal)
        });
        let eddies: Vec<f64> = match &self.subgrid {
            Some(s) => (s.viscosity.iter().zip(&density))
                .map(|(nu, rho)| nu * rho)
                .collect(),
            None => Vec::new(),
        };
        let gravity = self.acceleration.length();
        let (compute, grid) = (&self.compute, &self.links);
        burning.burn(compute, grid, warmth, &density, &eddies, gravity, dt);
        self.burning = Some(burning);
    }

    /// Mêle de l'air frais au gaz, à volume constant.
    fn renew(&mut self, dt: f64) {
        let Some(warmth) = &mut self.warmth else {
            return;
        };
        let nominal = self.fluid.density();
        let room = warmth.heat.reference();
        let fresh = warmth.density(room, nominal);
        for (i, rate) in self.renewal.iter().enumerate().filter(|(_, r)| **r > 0.0) {
            let kept = 1.0 / (1.0 + rate * dt);
            let t = &mut warmth.temperature[i];
            // `ρ T` est le même partout : la moyenne porte sur `1/T`.
            *t = 1.0 / (kept / *t + (1.0 - kept) / room);
            if let Some(burning) = &mut self.burning {
                burning.renew(i, kept, fresh);
            }
        }
    }

    /// Un pas de Runge-Kutta, avec les corps au milieu de leur trajet. En cas d'erreur,
    /// l'état est inchangé.
    pub(crate) fn step_mixed(&mut self, dt: f64) -> Result<(), FluidError> {
        let mut mixed = std::mem::take(&mut self.mixed);
        let mut warmth = self.warmth.take();
        let before = (
            warmth.clone(),
            mixed.potential.clone(),
            self.burning.clone(),
        );
        if let Some(warmth) = &warmth {
            self.burn(warmth, dt);
        }
        let result = self.stages(&mut mixed, &mut warmth, dt);
        self.mixed = mixed;
        match result {
            Ok(mut bodies) => {
                if let Some(burning) = &mut self.burning {
                    burning.finish();
                    if let Some(warmth) = &warmth {
                        burning.shine(&mut bodies, warmth.heat.reference(), dt);
                    }
                }
                if let Some(warmth) = &mut warmth {
                    std::mem::swap(&mut warmth.temperature, &mut warmth.stage);
                }
                self.warmth = warmth;
                self.bodies = bodies;
                std::mem::swap(&mut self.velocity, &mut self.stage);
                self.renew(dt);
                self.time += dt;
                Ok(())
            }
            Err(error) => {
                (self.warmth, self.mixed.potential, self.burning) = before;
                Err(error)
            }
        }
    }

    fn stages(
        &mut self,
        mixed: &mut Mixed,
        warmth: &mut Option<Warmth>,
        dt: f64,
    ) -> Result<Vec<Body>, FluidError> {
        let (grid, compute, n) = (self.grid, self.compute.clone(), self.grid.len());
        let mut bodies = self.bodies.clone();
        for body in &mut bodies {
            body.drift(0.5 * dt);
        }
        let places: Vec<_> = bodies.iter().map(|b| (b.position, b.orientation)).collect();
        if mixed.placed != places {
            mixed.obstacle = Obstacle::new(&grid, &compute, &bodies);
            mixed.placed = places;
        }
        let obstacle = &mixed.obstacle;
        let borders = obstacle.immersion.borders(&grid, &bodies);
        if let Some(warmth) = warmth {
            // Un corps qui avance recouvre du fluide : il lui prend sa température.
            for (body, contact) in bodies.iter().zip(&obstacle.cells) {
                for &i in &contact.covers {
                    warmth.temperature[i] = body.temperature;
                    if let Some(burning) = &mut self.burning {
                        let density = warmth.density(body.temperature, self.fluid.density());
                        burning.clear(i, density);
                    }
                }
            }
            warmth.stage.clone_from(&warmth.temperature);
            if let Some(burning) = &mut self.burning {
                burning.start();
            }
        }
        self.stage.clone_from(&self.velocity);
        mixed.potential.resize(n, 0.0);
        let start = bodies.clone();
        let mut heating: Option<Heating> = None;
        let mut ends = Vec::new();
        let origin = warmth.as_ref().map_or(0.0, |w| w.pressure);
        for (stage, [first, previous]) in STAGES.into_iter().enumerate() {
            let medium = self.medium(warmth.as_ref(), &bodies, obstacle);
            let carrier = obstacle.immersion.mix(&grid, &bodies, &self.stage);
            let seen = bodies.clone();
            self.kick(
                &medium,
                warmth.as_ref(),
                &carrier,
                obstacle,
                &mut bodies,
                dt,
            );
            for (u, start) in self.stage.iter_mut().zip(&self.velocity) {
                compute.for_each_mut(u, |i, u| *u = first * start[i] + previous * *u);
            }
            if let Some(warmth) = warmth.as_mut() {
                let heating = heating.take().unwrap_or_else(|| {
                    let power = self.powers(warmth, &medium, &seen, obstacle);
                    self.swell(warmth, power, obstacle)
                });
                self.carry_gases(
                    warmth,
                    &medium,
                    &carrier,
                    obstacle,
                    &mixed.vent,
                    dt,
                    [first, previous],
                );
                let heats = self.heat_up(warmth, &carrier, &heating, obstacle, &seen, dt);
                for ((body, start), heat) in bodies.iter_mut().zip(&start).zip(heats) {
                    body.warm(heat);
                    let last = first * start.temperature + previous * body.temperature;
                    ends.push(last);
                }
                let gas = warmth.heat.is_gas();
                let pressure = first * origin + previous * warmth.pressure;
                let (old, now) = (&warmth.temperature, warmth.pressure);
                // La masse volumique d'un gaz se conserve, pas sa température.
                compute.for_each_mut(&mut warmth.stage, |i, t| {
                    *t = if gas {
                        pressure / (first * origin / old[i] + previous * now / *t)
                    } else {
                        first * old[i] + previous * *t
                    };
                });
                warmth.pressure = pressure;
                for (contact, end) in obstacle.cells.iter().zip(ends.drain(..)) {
                    for &i in &contact.covers {
                        warmth.stage[i] = end;
                    }
                }
            }
            for (body, start) in bodies.iter_mut().zip(&start) {
                body.blend(start, first, previous);
            }
            let mut swelling = vec![0.0; n];
            if let Some(warmth) = warmth.as_mut() {
                if warmth.stage.iter().any(|t| !t.is_finite())
                    || (warmth.heat.is_gas() && warmth.stage.iter().any(|t| *t <= 0.0))
                    || self.burning.as_ref().is_some_and(|b| !b.is_finite())
                {
                    return Err(FluidError::Diverged);
                }
                let power = self.powers(warmth, &medium, &bodies, obstacle);
                let next = self.swell(warmth, power, obstacle);
                swelling = next.divergence();
                mixed.vent.clone_from(&next.vent);
                heating = Some(next);
            }
            let density = self.densities(warmth.as_ref());
            let share = SHARES[stage] * dt;
            let mut potential = compute.map_from(HEAVY, n, |i| mixed.potential[i] * share);
            let system = self.system(&density, obstacle, &borders, &bodies);
            self.stage = self.project_mixed(
                &system,
                &density,
                obstacle,
                &mut bodies,
                &swelling,
                &mut potential,
                dt,
            )?;
            if stage + 1 == STAGES.len() {
                mixed.potential = potential.iter().map(|p| p / share).collect();
                mixed.swelling = swelling;
            }
        }
        if self.stage.iter().flatten().any(|u| !u.is_finite())
            || !bodies.iter().all(Body::is_finite)
        {
            return Err(FluidError::Diverged);
        }
        mixed.carrier = obstacle.immersion.mix(&grid, &bodies, &self.stage);
        for (body, covers) in bodies.iter().zip(&obstacle.immersion.covers) {
            for &(axis, i, _) in covers {
                if obstacle.immersion.open(axis, i) == 0.0 {
                    self.stage[axis][i] = body.speed_at(grid.face_center(axis, i), axis);
                }
            }
        }
        for body in &mut bodies {
            body.drift(0.5 * dt);
        }
        Ok(bodies)
    }

    /// Avance le combustible, l'oxygène et la fumée de l'étage. `vent` : sortie par l'air
    /// frais quand `carrier` a été calculé.
    #[allow(clippy::too_many_arguments)]
    fn carry_gases(
        &mut self,
        warmth: &Warmth,
        medium: &Medium,
        carrier: &Faces,
        o: &Obstacle,
        vent: &[f64],
        dt: f64,
        weights: [f64; 2],
    ) {
        let Some(mut burning) = self.burning.take() else {
            return;
        };
        let (grid, t) = (&self.links, &warmth.stage);
        let prandtl = self.subgrid.as_ref().map_or(1.0, |s| s.prandtl);
        let capacity = warmth.heat.capacity();
        // Le gaz se mêle aussi vite que la chaleur se répand (nombre de Lewis 1).
        let calm = (self.compute).map_from(HEAVY, t.len(), |i| warmth.conductivity(t[i]));
        let mix = |a: usize, i: usize| {
            let Some(j) = grid.neighbor(i, a, false) else {
                return 0.0;
            };
            let calm = 0.5 * (calm[i] + calm[j]) / capacity;
            let stirred = if medium.eddies.is_empty() {
                0.0
            } else {
                0.5 * (medium.eddies[i] + medium.eddies[j]) / prandtl
            };
            (calm + stirred) * o.passes(a, i)
        };
        let mixing: Faces =
            std::array::from_fn(|a| (self.compute).map_from(HEAVY, t.len(), |i| mix(a, i)));
        // La divergence vraie, à l'erreur de la pression près : la masse se conserve.
        let loss = |i: usize| divergence(grid, carrier, i) - vent.get(i).copied().unwrap_or(0.0);
        burning.carry(
            &self.compute,
            grid,
            warmth,
            carrier,
            &medium.density,
            &mixing,
            loss,
            dt,
            weights,
        );
        self.burning = Some(burning);
    }

    /// Avance la vitesse de l'étage et les corps de `dt`, sans la pression. Ce que
    /// l'un perd par frottement, l'autre le reçoit.
    fn kick(
        &mut self,
        medium: &Medium,
        warmth: Option<&Warmth>,
        carrier: &Faces,
        o: &Obstacle,
        bodies: &mut [Body],
        dt: f64,
    ) {
        let (grid, n) = (self.links.clone(), self.grid.len());
        let rubbing: Faces = std::array::from_fn(|a| {
            (self.compute).map_from(HEAVY, n, |i| self.rubbing(medium, warmth, a, i))
        });
        let mut stage = std::mem::take(&mut self.stage);
        for (a, u) in stage.iter_mut().enumerate() {
            self.compute.for_each_mut_from(HEAVY, u, |i, u| {
                let rate = self.pull(medium, warmth, carrier, a, i);
                *u += dt * (rate + rubbing[a][i] / self.face_density(&medium.density, a, i));
            });
        }
        let volume = grid.cell_volume();
        for (rank, body) in bodies.iter_mut().enumerate() {
            let mut given = [DVec3::ZERO; 2];
            let mut give = |axis: usize, i: usize, amount: f64| {
                let mut push = DVec3::ZERO;
                push[axis] = amount * volume;
                given[0] += push;
                given[1] += (grid.face_center(axis, i) - body.position).cross(push);
            };
            // Le frottement se compense entre faces voisines : la part tombée dans le corps
            // est à lui.
            for &(axis, i, share) in &o.immersion.covers[rank] {
                give(axis, i, share * rubbing[axis][i] * dt);
            }
            for (axis, contact) in o.faces[rank].iter().enumerate() {
                for &(i, tie) in &contact.ties {
                    let wall = body.speed_at(grid.face_center(axis, i), axis);
                    let density = self.face_density(&medium.density, axis, i);
                    let film = warmth.map_or(1.0, |w| {
                        let behind = grid.neighbor(i, axis, false).unwrap_or(i);
                        w.heat.scale(0.5 * (w.stage[i] + w.stage[behind]))
                    });
                    let hold = self.fluid.viscosity() * film * tie * dt / density;
                    let u = &mut stage[axis][i];
                    *u = (*u + hold * wall) / (1.0 + hold);
                    let open = o.immersion.open(axis, i);
                    give(axis, i, density * open * hold * (*u - wall));
                }
                for &i in &contact.covers {
                    let wall = body.speed_at(grid.face_center(axis, i), axis);
                    let density = self.face_density(&medium.density, axis, i);
                    let open = o.immersion.open(axis, i);
                    // Une fente n'a ni transport ni frottement pour la freiner : elle ne va pas
                    // plus vite que ce que permet l'air libre voisin.
                    let most = (o.immersion.beside(&grid, axis, i))
                        .map(|j| FASTEST_SLIT * (stage[axis][j] - wall).abs())
                        .fold(0.0, f64::max);
                    let u = &mut stage[axis][i];
                    let before = *u;
                    // Le fluide de la part libre suit le corps d'autant mieux qu'elle est mince
                    // et qu'il est visqueux. Sans ce retard, un corps entraînerait une couche
                    // d'air de plus : une boule large de 8 mailles, 15 % d'accélération en moins.
                    let hold = if open > SLIT {
                        let near = 0.5 * open * grid.spacing[axis];
                        self.fluid.viscosity() * dt / (density * near * near)
                    } else {
                        f64::INFINITY
                    };
                    *u = wall + ((before - wall) / (1.0 + hold)).clamp(-most, most);
                    give(axis, i, density * open * (before - *u));
                }
            }
            body.kick(self.acceleration, dt);
            body.push(given);
            body.received[0] += given[0];
            body.received[1] += given[1];
        }
        self.stage = stage;
    }

    /// Avance la température de l'étage de `dt` ; rend la chaleur reçue par chaque corps
    /// (J).
    fn heat_up(
        &self,
        warmth: &mut Warmth,
        carrier: &Faces,
        heating: &Heating,
        o: &Obstacle,
        bodies: &[Body],
        dt: f64,
    ) -> Vec<f64> {
        let Heating {
            power,
            rise,
            swelling,
            ..
        } = heating;
        let old = std::mem::take(&mut warmth.stage);
        let (grid, n, nominal) = (&self.links, old.len(), self.fluid.density());
        let mut new = if warmth.heat.is_gas() {
            // `∂ρ/∂t = −∇·(ρ u)` : la dilatation porte déjà la chaleur reçue.
            let density = self
                .compute
                .map_from(HEAVY, n, |i| warmth.density(old[i], nominal));
            let at_wall = |t| Some(warmth.density(t, nominal));
            let later = warmth.pressure + dt * rise;
            self.compute.map_from(HEAVY, n, |i| {
                let carried = warmth.carry(grid, carrier, &density, at_wall, i);
                let next = density[i] + dt * (carried - density[i] * swelling[i]);
                old[i] * density[i] / next * (later / warmth.pressure)
            })
        } else {
            self.compute.map_from(HEAVY, n, |i| {
                let carried = warmth.carry(grid, carrier, &old, Some, i);
                old[i] + dt * (carried + power[i] / warmth.volumetric(old[i]))
            })
        };
        let volume = self.grid.cell_volume();
        let mut heats = vec![0.0; bodies.len()];
        for (rank, body) in bodies.iter().enumerate() {
            let contact = &o.cells[rank];
            if body.capacity.is_none() {
                continue;
            }
            // Bilan des mailles libres, comptées entières : le transport s'y conserve aussi.
            for &(i, tie) in &contact.ties {
                let capacity = warmth.volumetric(old[i]);
                let film = 0.5 * (old[i] + body.temperature);
                let hold = warmth.conductivity(film) * tie * dt / capacity;
                // Le lien compté dans `power` devient implicite.
                new[i] = (new[i] + hold * old[i]) / (1.0 + hold);
                heats[rank] += volume * capacity * hold * (new[i] - body.temperature);
            }
            for &i in &contact.covers {
                heats[rank] += volume * dt * power[i];
                if !warmth.heat.is_gas() {
                    let carried = warmth.carry(grid, carrier, &old, Some, i);
                    heats[rank] += volume * dt * warmth.volumetric(old[i]) * carried;
                }
            }
        }
        warmth.pressure += dt * rise;
        warmth.stage = new;
        heats
    }

    fn system<'a>(
        &'a self,
        density: &[f64],
        o: &Obstacle,
        borders: &[Vec<(usize, [DVec3; 2])>],
        bodies: &[Body],
    ) -> Weighted<'a> {
        let (grid, n) = (&self.links, self.grid.len());
        let weights: Faces = std::array::from_fn(|a| {
            self.compute.map_from(HEAVY, n, |i| {
                if grid.is_invariant(a) || grid.neighbor(i, a, false).is_none() {
                    return 0.0;
                }
                let h = grid.spacing[a];
                o.immersion.open(a, i) / (self.face_density(density, a, i) * h * h)
            })
        });
        let bodies = (bodies.iter().zip(borders))
            .map(|(body, borders)| Reaction {
                borders: borders.clone(),
                body: body.clone(),
                mass: grid.cell_volume(),
            })
            .collect();
        let typical = if density.is_empty() {
            self.fluid.density()
        } else {
            self.compute.sum(n, |i| density[i]) / n as f64
        };
        Weighted {
            grid,
            compute: &self.compute,
            poisson: &self.poisson,
            weights,
            bodies,
            density: typical,
        }
    }

    /// Donne au débit moyen la divergence `swelling`, par la pression `potential` (Pa·s),
    /// qui part d'une estimation et pousse aussi les corps.
    #[allow(clippy::too_many_arguments)]
    fn project_mixed(
        &self,
        system: &Weighted,
        density: &[f64],
        o: &Obstacle,
        bodies: &mut [Body],
        swelling: &[f64],
        potential: &mut [f64],
        dt: f64,
    ) -> Result<Faces, FluidError> {
        let grid = &self.links;
        let mixed = o.immersion.mix(grid, bodies, &self.stage);
        let source = (self.compute).map_from(HEAVY, grid.len(), |i| {
            swelling[i] - divergence(grid, &mixed, i)
        });
        system
            .solve(&source, potential, self.volume_error / dt)
            .map_err(|_| FluidError::Diverged)?;
        for (body, impulse) in bodies.iter_mut().zip(system.impulses(potential)) {
            body.push(impulse);
            body.received[0] += impulse[0];
            body.received[1] += impulse[1];
        }
        let potential = &*potential;
        Ok(std::array::from_fn(|a| {
            self.compute.map_from(HEAVY, grid.len(), |i| {
                let u = self.stage[a][i];
                if grid.is_invariant(a) {
                    return u;
                }
                grid.neighbor(i, a, false).map_or(u, |j| {
                    let slope = (potential[i] - potential[j]) / grid.spacing[a];
                    u - slope / self.face_density(density, a, i)
                })
            })
        }))
    }

    pub(crate) fn mixed_pressure(&self) -> Vec<f64> {
        let n = self.grid.len();
        let (p, o) = (&self.mixed.potential, &self.mixed.obstacle);
        if p.is_empty() {
            return vec![0.0; n];
        }
        let mean = self.compute.sum(n, |i| o.open(i) * p[i]) / self.compute.sum(n, |i| o.open(i));
        p.iter().map(|p| p - mean).collect()
    }

    /// Énergie cinétique du fluide seul.
    pub(crate) fn mixed_energy(&self) -> f64 {
        let nominal = self.fluid.density();
        let density = |i: usize| {
            (self.warmth.as_ref()).map_or(nominal, |w| w.density(w.temperature[i], nominal))
        };
        let o = &self.mixed.obstacle.immersion;
        let twice = self.compute.sum(self.grid.len(), |i| {
            (0..3)
                .map(|a| {
                    let behind = self.links.neighbor(i, a, false).unwrap_or(i);
                    let u = self.velocity[a][i];
                    0.5 * (density(i) + density(behind)) * o.open(a, i) * u * u
                })
                .sum()
        });
        0.5 * twice * self.grid.cell_volume()
    }

    pub(crate) fn mixed_divergence(&self) -> f64 {
        let Mixed {
            carrier, swelling, ..
        } = &self.mixed;
        if swelling.is_empty() {
            return 0.0;
        }
        (0..self.grid.len())
            .map(|i| (divergence(&self.links, carrier, i) - swelling[i]).abs())
            .fold(0.0, f64::max)
    }

    /// Vitesse moyenne du fluide et des corps sur toute la boîte (m/s) : le débit par
    /// unité de section.
    pub fn mean_velocity(&self) -> DVec3 {
        let faces = if self.mixed.carrier[0].is_empty() || !self.is_mixed() {
            &self.velocity
        } else {
            &self.mixed.carrier
        };
        let n = self.grid.len();
        DVec3::from_array(std::array::from_fn(|a| {
            self.compute.sum(n, |i| faces[a][i]) / n as f64
        }))
    }

    /// Masse volumique au centre des mailles (kg/m³).
    pub fn density(&self) -> Vec<f64> {
        let nominal = self.fluid.density();
        match &self.warmth {
            Some(w) => (w.temperature.iter())
                .map(|t| w.density(*t, nominal))
                .collect(),
            None => vec![nominal; self.grid.len()],
        }
    }
}
