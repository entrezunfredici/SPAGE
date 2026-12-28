//! Gaz compressible : ondes de choc et souffle d'une explosion. Voir
//! `.agents/knowledge/physics/fluid-dynamics/blast-waves.md`.

use engine_core::{Compute, DVec3};

use crate::FluidError;

/// Part de maille qu'une onde traverse au plus en un pas.
const COURANT: f64 = 0.8;

/// Bord de la boîte d'un [`Blast`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    /// Paroi rigide : l'onde s'y réfléchit.
    Wall,
    /// Ouverture : l'onde sort. Une petite part se réfléchit.
    Open,
}

/// Masse volumique, vitesse et pression.
type Primitive = [f64; 5];
/// Masse, quantité de mouvement et énergie par unité de volume.
type Conserved = [f64; 5];

/// Gaz parfait sans viscosité ni conduction (équations d'Euler), sur une grille de cubes.
/// Volumes finis d'ordre 2 (MUSCL-Hancock, limiteur minmod) et flux HLLC : masse et énergie
/// se conservent entre des parois.
#[derive(Debug, Clone)]
pub struct Blast {
    cells: [usize; 3],
    side: f64,
    edges: [[Edge; 2]; 3],
    /// Rapport des chaleurs massiques.
    index: f64,
    ambient: Primitive,
    state: Vec<Conserved>,
    solid: Vec<bool>,
    /// Mailles (de, à) hors desquelles le gaz est encore au repos.
    active: Option<[[usize; 2]; 3]>,
    compute: Compute,
    time: f64,
}

impl Blast {
    /// Gaz au repos de masse volumique `density` (kg/m³) et de pression `pressure` (Pa), dans
    /// une boîte de `cells` cubes de côté `side` (m), coin bas à l'origine. `index` : rapport
    /// des chaleurs massiques, 1,4 pour l'air.
    pub fn new(
        cells: [usize; 3],
        side: f64,
        edges: [[Edge; 2]; 3],
        density: f64,
        pressure: f64,
        index: f64,
    ) -> Result<Self, FluidError> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        if cells.contains(&0) || !positive(side) {
            return Err(FluidError::InvalidInput("grille non vide"));
        }
        if !(positive(density) && positive(pressure) && positive(index - 1.0)) {
            return Err(FluidError::InvalidInput(
                "masse volumique et pression strictement positives, index plus grand que 1",
            ));
        }
        let ambient = [density, 0.0, 0.0, 0.0, pressure];
        let n = cells.iter().product();
        let mut blast = Self {
            cells,
            side,
            edges,
            index,
            ambient,
            state: Vec::new(),
            solid: vec![false; n],
            active: None,
            compute: Compute::new(),
            time: 0.0,
        };
        blast.state = vec![blast.conserved(&ambient); n];
        Ok(blast)
    }

    /// Politique de calcul parallèle ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Nombre de mailles sur chaque axe.
    pub fn cells(&self) -> [usize; 3] {
        self.cells
    }

    /// Côté d'une maille, en m.
    pub fn side(&self) -> f64 {
        self.side
    }

    /// Temps simulé, en s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Pression du gaz au repos, en Pa.
    pub fn ambient_pressure(&self) -> f64 {
        self.ambient[4]
    }

    /// Centre de la maille, en m.
    pub fn cell_center(&self, index: usize) -> DVec3 {
        let c = self.coordinates(index);
        self.side * DVec3::from_array(c.map(|c| c as f64 + 0.5))
    }

    fn coordinates(&self, i: usize) -> [usize; 3] {
        let [nx, ny, _] = self.cells;
        [i % nx, i / nx % ny, i / (nx * ny)]
    }

    fn rank(&self, c: [usize; 3]) -> usize {
        c[0] + self.cells[0] * (c[1] + self.cells[1] * c[2])
    }

    /// Maille qui contient `x`, si elle est dans la boîte.
    pub fn cell_at(&self, x: DVec3) -> Option<usize> {
        let mut c = [0; 3];
        for (a, c) in c.iter_mut().enumerate() {
            let at = (x[a] / self.side).floor();
            if !(at >= 0.0 && at < self.cells[a] as f64) {
                return None;
            }
            *c = at as usize;
        }
        Some(self.rank(c))
    }

    /// Choisit l'état de chaque maille : masse volumique (kg/m³), vitesse (m/s) et pression
    /// (Pa) en son centre.
    pub fn fill(&mut self, state: impl Fn(DVec3) -> (f64, DVec3, f64)) -> Result<(), FluidError> {
        let mut next = Vec::with_capacity(self.state.len());
        for i in 0..self.state.len() {
            let (density, u, pressure) = state(self.cell_center(i));
            if !(density > 0.0 && pressure > 0.0 && u.is_finite())
                || !(density + pressure).is_finite()
            {
                return Err(FluidError::InvalidInput("état de gaz positif et fini"));
            }
            next.push(self.conserved(&[density, u.x, u.y, u.z, pressure]));
        }
        self.state = next;
        self.active = Some(self.cells.map(|n| [0, n]));
        Ok(())
    }

    /// Libère d'un coup `energy` (J) dans la boule de centre `center` et de rayon `radius`
    /// (m), en chauffant le gaz sans le déplacer. Refusée si aucune maille libre n'a son
    /// centre dans la boule.
    pub fn release(&mut self, center: DVec3, radius: f64, energy: f64) -> Result<(), FluidError> {
        if !(energy.is_finite() && energy > 0.0 && radius.is_finite() && radius > 0.0) {
            return Err(FluidError::InvalidInput(
                "énergie et rayon strictement positifs",
            ));
        }
        let inside: Vec<usize> = (0..self.state.len())
            .filter(|&i| !self.solid[i] && self.cell_center(i).distance(center) <= radius)
            .collect();
        if inside.is_empty() {
            return Err(FluidError::InvalidInput(
                "boule qui contient le centre d'une maille libre",
            ));
        }
        let share = energy / (inside.len() as f64 * self.side.powi(3));
        for i in inside {
            self.state[i][4] += share;
            let c = self.coordinates(i);
            self.disturb(c);
        }
        Ok(())
    }

    fn disturb(&mut self, c: [usize; 3]) {
        let area = self.active.get_or_insert(c.map(|c| [c, c + 1]));
        for (range, c) in area.iter_mut().zip(c) {
            *range = [range[0].min(c), range[1].max(c + 1)];
        }
    }

    /// Mailles occupées par un solide : le gaz se réfléchit dessus. Une maille libérée prend
    /// la moyenne de ses voisines libres.
    pub fn set_solid(&mut self, solid: impl Fn(DVec3) -> bool + Sync) {
        let now = self
            .compute
            .map(self.state.len(), |i| solid(self.cell_center(i)));
        let freed: Vec<usize> = (0..now.len())
            .filter(|&i| self.solid[i] && !now[i])
            .collect();
        for i in freed {
            let c = self.coordinates(i);
            let around: Vec<Conserved> = (0..3)
                .flat_map(|a| [false, true].map(|high| (a, high)))
                .filter_map(|(a, high)| self.beside(c, a, high))
                .filter(|&j| !self.solid[j])
                .map(|j| self.state[j])
                .collect();
            self.state[i] = if around.is_empty() {
                self.conserved(&self.ambient)
            } else {
                std::array::from_fn(|k| {
                    around.iter().map(|s| s[k]).sum::<f64>() / around.len() as f64
                })
            };
            if self.active.is_some() {
                self.disturb(c);
            }
        }
        self.solid = now;
    }

    /// Vrai si la maille est dans un solide.
    pub fn is_solid(&self, index: usize) -> bool {
        self.solid[index]
    }

    /// Pression dans la maille, en Pa ; celle du gaz au repos dans un solide.
    pub fn pressure(&self, index: usize) -> f64 {
        if self.solid[index] {
            self.ambient[4]
        } else {
            self.primitive(&self.state[index])[4]
        }
    }

    /// Masse volumique dans la maille, en kg/m³.
    pub fn density(&self, index: usize) -> f64 {
        self.state[index][0]
    }

    /// Vitesse du gaz dans la maille, en m/s.
    pub fn velocity(&self, index: usize) -> DVec3 {
        let [m, x, y, z, _] = self.state[index];
        DVec3::new(x, y, z) / m
    }

    /// Masse (kg) et énergie (J) du gaz hors des solides.
    pub fn totals(&self) -> [f64; 2] {
        let over = |k: usize| {
            self.compute.sum(self.state.len(), |i| {
                if self.solid[i] { 0.0 } else { self.state[i][k] }
            })
        };
        [over(0), over(4)].map(|sum| sum * self.side.powi(3))
    }

    /// Plus grand écart de pression avec le gaz au repos, en Pa.
    pub fn greatest_overpressure(&self) -> f64 {
        (0..self.state.len())
            .map(|i| (self.pressure(i) - self.ambient[4]).abs())
            .fold(0.0, f64::max)
    }

    /// Avance de `duration` (s) ; rend le nombre de pas. En cas d'erreur, l'état est celui du
    /// dernier pas réussi.
    pub fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        if !(duration.is_finite() && duration > 0.0) {
            return Err(FluidError::InvalidInput("durée strictement positive"));
        }
        let compute = self.compute.clone();
        compute.inside(|| {
            let start = self.time;
            let (mut done, mut steps) = (0.0, 0);
            while done < duration && self.active.is_some() {
                let most = self.max_time_step();
                let left = duration - done;
                if most < 1e-9 * duration || most.is_nan() {
                    return Err(FluidError::Diverged);
                }
                self.step(most.min(left))?;
                steps += 1;
                done = if left <= most { duration } else { done + most };
                self.time = start + done;
            }
            self.time = start + duration;
            Ok(steps)
        })
    }

    fn max_time_step(&self) -> f64 {
        let fastest = self
            .compute
            .map(self.state.len(), |i| {
                if self.is_quiet(i, 0) || self.solid[i] {
                    return 0.0;
                }
                let w = self.primitive(&self.state[i]);
                let sound = (self.index * w[4] / w[0]).sqrt();
                (0..3)
                    .filter(|&a| self.cells[a] > 1)
                    .map(|a| w[1 + a].abs() + sound)
                    .sum()
            })
            .into_iter()
            .fold(0.0, f64::max);
        COURANT * self.side / fastest
    }

    /// Vrai à plus de `margin` mailles de tout ce qui bouge.
    fn is_quiet(&self, i: usize, margin: usize) -> bool {
        let Some(area) = self.active else {
            return true;
        };
        (self.coordinates(i).iter().zip(area))
            .any(|(&c, [from, to])| c + margin < from || c >= to + margin)
    }

    fn conserved(&self, w: &Primitive) -> Conserved {
        let [density, x, y, z, pressure] = *w;
        let kinetic = 0.5 * density * (x * x + y * y + z * z);
        [
            density,
            density * x,
            density * y,
            density * z,
            pressure / (self.index - 1.0) + kinetic,
        ]
    }

    fn primitive(&self, s: &Conserved) -> Primitive {
        let [density, x, y, z, energy] = *s;
        let kinetic = 0.5 * (x * x + y * y + z * z) / density;
        [
            density,
            x / density,
            y / density,
            z / density,
            (self.index - 1.0) * (energy - kinetic),
        ]
    }

    fn beside(&self, mut c: [usize; 3], a: usize, high: bool) -> Option<usize> {
        if high {
            c[a] += 1;
            (c[a] < self.cells[a]).then(|| self.rank(c))
        } else {
            (c[a] > 0).then(|| {
                c[a] -= 1;
                self.rank(c)
            })
        }
    }

    /// Ce que voit une maille au-delà d'une face sans gaz : son reflet, ou elle-même devant
    /// une ouverture.
    fn ghost(&self, w: &Primitive, a: usize, outside: Option<bool>) -> Primitive {
        let wall = outside.is_none_or(|high| self.edges[a][usize::from(high)] == Edge::Wall);
        let mut ghost = *w;
        if wall {
            ghost[1 + a] = -ghost[1 + a];
        }
        ghost
    }

    fn step(&mut self, dt: f64) -> Result<(), FluidError> {
        let n = self.state.len();
        let compute = &self.compute;
        let rate = dt / self.side;
        let w = compute.map(n, |i| {
            if self.is_quiet(i, 3) {
                self.ambient
            } else {
                self.primitive(&self.state[i])
            }
        });
        // Voisine d'une maille libre : son état, ou un reflet.
        let seen = |i: usize, c: [usize; 3], a: usize, high: bool| match self.beside(c, a, high) {
            Some(j) if !self.solid[j] => w[j],
            Some(_) => self.ghost(&w[i], a, None),
            None => self.ghost(&w[i], a, Some(high)),
        };
        let active: Vec<usize> = (0..3).filter(|&a| self.cells[a] > 1).collect();
        // États aux deux faces de chaque axe, avancés d'un demi-pas.
        let sides = compute.map(n, |i| {
            let here = w[i];
            let mut sides = [[here; 2]; 3];
            if self.solid[i] || self.is_quiet(i, 2) {
                return sides;
            }
            let c = self.coordinates(i);
            let mut change = [0.0; 5];
            for &a in &active {
                let (before, after) = (seen(i, c, a, false), seen(i, c, a, true));
                let slope: Primitive = std::array::from_fn(|k| {
                    let (l, r) = (here[k] - before[k], after[k] - here[k]);
                    if l * r <= 0.0 {
                        0.0
                    } else {
                        0.5 * l.abs().min(r.abs()).copysign(l)
                    }
                });
                sides[a] = [
                    std::array::from_fn(|k| here[k] - slope[k]),
                    std::array::from_fn(|k| here[k] + slope[k]),
                ];
                let [low, high] = sides[a].map(|w| self.flux(&w, a));
                for k in 0..5 {
                    change[k] += 0.5 * rate * (low[k] - high[k]);
                }
            }
            for &a in &active {
                for side in &mut sides[a] {
                    let mut s = self.conserved(side);
                    for k in 0..5 {
                        s[k] += change[k];
                    }
                    let next = self.primitive(&s);
                    // Près du vide, l'ordre 1 reste positif.
                    *side = if next[0] > 0.0 && next[4] > 0.0 {
                        next
                    } else {
                        here
                    };
                }
            }
            sides
        });
        // Flux à la face basse de chaque maille ; la face haute du bord est à part.
        let through = |i: usize, a: usize| -> [f64; 5] {
            let c = self.coordinates(i);
            let below = self.beside(c, a, false);
            let free = |j: usize| !self.solid[j];
            match (below.filter(|&j| free(j)), free(i)) {
                (Some(j), true) => self.hllc(&sides[j][a][1], &sides[i][a][0], a),
                (None, true) => {
                    let right = &sides[i][a][0];
                    let outside = below.is_none().then_some(false);
                    self.hllc(&self.ghost(right, a, outside), right, a)
                }
                (Some(j), false) => {
                    let left = &sides[j][a][1];
                    self.hllc(left, &self.ghost(left, a, None), a)
                }
                (None, false) => [0.0; 5],
            }
        };
        let fluxes: Vec<Vec<[f64; 5]>> = (active.iter())
            .map(|&a| {
                compute.map(n, |i| {
                    if self.is_quiet(i, 2) {
                        [0.0; 5]
                    } else {
                        through(i, a)
                    }
                })
            })
            .collect();
        let next = compute.map(n, |i| {
            let mut state = self.state[i];
            if self.solid[i] || self.is_quiet(i, 1) {
                return state;
            }
            let c = self.coordinates(i);
            for (&a, flux) in active.iter().zip(&fluxes) {
                let high = match self.beside(c, a, true) {
                    Some(j) => flux[j],
                    None => {
                        let left = &sides[i][a][1];
                        self.hllc(left, &self.ghost(left, a, Some(true)), a)
                    }
                };
                for k in 0..5 {
                    state[k] += rate * (flux[i][k] - high[k]);
                }
            }
            state
        });
        let sound = |s: &Conserved| {
            let w = self.primitive(s);
            w[0] > 0.0 && w[4] > 0.0 && w[4].is_finite()
        };
        if !compute.map(n, |i| sound(&next[i])).into_iter().all(|ok| ok) {
            return Err(FluidError::Diverged);
        }
        self.state = next;
        if let Some(area) = &mut self.active {
            for (range, n) in area.iter_mut().zip(self.cells) {
                *range = [range[0].saturating_sub(1), (range[1] + 1).min(n)];
            }
        }
        Ok(())
    }

    fn flux(&self, w: &Primitive, a: usize) -> [f64; 5] {
        let s = self.conserved(w);
        let u = w[1 + a];
        let mut flux = s.map(|s| s * u);
        flux[1 + a] += w[4];
        flux[4] += w[4] * u;
        flux
    }

    /// Flux de Toro, Spruce et Speares entre deux états, vitesses d'onde de Davis.
    fn hllc(&self, l: &Primitive, r: &Primitive, a: usize) -> [f64; 5] {
        let sound = |w: &Primitive| (self.index * w[4] / w[0]).sqrt();
        let (ul, ur) = (l[1 + a], r[1 + a]);
        let (cl, cr) = (sound(l), sound(r));
        let slow = (ul - cl).min(ur - cr);
        let fast = (ul + cl).max(ur + cr);
        if slow >= 0.0 {
            return self.flux(l, a);
        }
        if fast <= 0.0 {
            return self.flux(r, a);
        }
        let (ml, mr) = (l[0] * (slow - ul), r[0] * (fast - ur));
        let middle = (r[4] - l[4] + ml * ul - mr * ur) / (ml - mr);
        let (w, wave, u, m) = if middle >= 0.0 {
            (l, slow, ul, ml)
        } else {
            (r, fast, ur, mr)
        };
        let s = self.conserved(w);
        let mut flux = self.flux(w, a);
        let density = m / (wave - middle);
        for k in 0..5 {
            let star = match k {
                0 => density,
                4 => density * (s[4] / w[0] + (middle - u) * (middle + w[4] / m)),
                k if k == 1 + a => density * middle,
                k => density * w[k],
            };
            flux[k] += wave * (star - s[k]);
        }
        flux
    }
}
