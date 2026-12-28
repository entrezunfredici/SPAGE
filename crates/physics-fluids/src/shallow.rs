//! Nappe d'eau peu profonde sur un sol qui a du relief : équations de Saint-Venant. Voir
//! `.agents/knowledge/physics/fluid-dynamics/shallow-water.md`.

use engine_core::Compute;

use crate::FluidError;

/// Sous cette épaisseur (m), une maille est sèche.
const DRY: f64 = 1e-6;
/// Part du côté d'une maille que l'onde la plus rapide traverse au plus en un pas interne.
const COURANT: f64 = 0.25;
/// Pas internes au plus par appel.
const MOST_STEPS: usize = 10_000;
/// Mailles à partir desquelles les fils se partagent le calcul.
const HEAVY: usize = 2048;

/// Une maille : épaisseur d'eau (m) et débit par mètre de large selon `x` et `y` (m²/s).
type State = [f64; 3];

/// Flux à travers une face : masse, quantité de mouvement normale vue de chaque côté, et
/// tangentielle.
#[derive(Debug, Clone, Copy, Default)]
struct Flux {
    mass: f64,
    before: f64,
    after: f64,
    along: f64,
}

/// Valeurs d'une maille sur l'un de ses bords.
#[derive(Debug, Clone, Copy)]
struct Side {
    depth: f64,
    bed: f64,
    /// Vitesse normale et tangentielle à la face.
    normal: f64,
    along: f64,
}

/// Nappe d'eau sur une grille horizontale.
#[derive(Debug, Clone)]
pub struct Shallow {
    /// Mailles, sans la rangée de bord.
    cells: [usize; 2],
    side: f64,
    gravity: f64,
    /// Viscosité cinématique (m²/s) et coefficient de frottement turbulent.
    viscosity: f64,
    friction: f64,
    /// Épaisseur d'une flaque au repos, en m.
    film: f64,
    /// L'eau tombe au bord au lieu d'y buter.
    open: bool,
    compute: Compute,
    // Tableaux avec une rangée de mailles de bord tout autour.
    bed: Vec<f64>,
    water: Vec<State>,
    /// Rectangle des mailles qui peuvent être mouillées : première et dernière exclue.
    active: [[usize; 2]; 2],
    /// Eau partie par les bords, en m³.
    drained: f64,
    faces: [Vec<Flux>; 2],
    rates: Vec<State>,
}

fn minmod(a: f64, b: f64) -> f64 {
    if a * b <= 0.0 {
        0.0
    } else if a.abs() < b.abs() {
        a
    } else {
        b
    }
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

impl Shallow {
    /// Sol plat et sec de `cells` mailles carrées de côté `side` (m), sous la pesanteur
    /// `gravity` (m/s²). Les bords sont des murs.
    pub fn new(cells: [usize; 2], side: f64, gravity: f64) -> Result<Self, FluidError> {
        if cells.iter().any(|n| !(1..=1 << 14).contains(n)) || !positive(side) {
            return Err(FluidError::InvalidGrid("mailles et côté d'une nappe"));
        }
        if !positive(gravity) {
            return Err(FluidError::InvalidInput("pesanteur strictement positive"));
        }
        let all = (cells[0] + 2) * (cells[1] + 2);
        Ok(Self {
            cells,
            side,
            gravity,
            viscosity: 0.0,
            friction: 0.0,
            film: 0.0,
            open: false,
            compute: Compute::serial(),
            bed: vec![0.0; all],
            water: vec![[0.0; 3]; all],
            active: [[1, 1], [1, 1]],
            drained: 0.0,
            faces: [vec![Flux::default(); all], vec![Flux::default(); all]],
            rates: vec![[0.0; 3]; all],
        })
    }

    /// Hauteur du sol (m) au centre des mailles.
    pub fn with_bed(mut self, bed: impl Fn([f64; 2]) -> f64) -> Result<Self, FluidError> {
        let beds: Vec<f64> = (0..self.len()).map(|i| bed(self.center(i))).collect();
        self.set_bed(&beds)?;
        Ok(self)
    }

    /// Épaisseur (m) et vitesse (m/s) de l'eau au centre des mailles.
    pub fn with_water(
        mut self,
        water: impl Fn([f64; 2]) -> (f64, [f64; 2]),
    ) -> Result<Self, FluidError> {
        for i in 0..self.len() {
            let (depth, [u, v]) = water(self.center(i));
            if !(depth.is_finite() && depth >= 0.0 && u.is_finite() && v.is_finite()) {
                return Err(FluidError::InvalidInput(
                    "eau d'épaisseur finie et positive",
                ));
            }
            let k = self.padded(i);
            self.water[k] = [depth, depth * u, depth * v];
        }
        self.active = [[1, 1], [self.cells[0] + 1, self.cells[1] + 1]];
        self.shrink();
        Ok(self)
    }

    /// Frottement sur le sol : `3 ν u / h²` (film laminaire, `viscosity` en m²/s) plus
    /// `friction · u² / h` (turbulent).
    pub fn with_friction(mut self, viscosity: f64, friction: f64) -> Result<Self, FluidError> {
        if ![viscosity, friction]
            .iter()
            .all(|x| x.is_finite() && *x >= 0.0)
        {
            return Err(FluidError::InvalidInput("frottement positif"));
        }
        (self.viscosity, self.friction) = (viscosity, friction);
        Ok(self)
    }

    /// Épaisseur (m) sous laquelle le bord d'une flaque au repos n'avance plus, tenu par la
    /// tension de surface.
    pub fn with_film(mut self, film: f64) -> Result<Self, FluidError> {
        if !(film.is_finite() && film >= 0.0) {
            return Err(FluidError::InvalidInput("épaisseur de flaque positive"));
        }
        self.film = film;
        Ok(self)
    }

    /// L'eau tombe au bord de la grille, au lieu d'y buter contre un mur.
    pub fn with_open_edges(mut self) -> Self {
        self.open = true;
        self
    }

    /// Répartit le calcul des grandes nappes ; ne change pas les résultats.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Nombre de mailles selon `x` et `y`.
    pub fn cells(&self) -> [usize; 2] {
        self.cells
    }

    /// Côté d'une maille, en m.
    pub fn side(&self) -> f64 {
        self.side
    }

    /// Nombre de mailles, rangées par `x` puis `y`.
    pub fn len(&self) -> usize {
        self.cells[0] * self.cells[1]
    }

    /// Vrai s'il n'y a pas d'eau.
    pub fn is_empty(&self) -> bool {
        self.active[0][0] >= self.active[1][0]
    }

    /// Centre d'une maille, en m depuis le coin de la grille.
    pub fn center(&self, i: usize) -> [f64; 2] {
        [i % self.cells[0], i / self.cells[0]].map(|k| (k as f64 + 0.5) * self.side)
    }

    /// Maille qui contient ce point ; `None` hors de la grille.
    pub fn cell_at(&self, x: [f64; 2]) -> Option<usize> {
        let at = x.map(|x| (x / self.side).floor());
        let inside = (0..2).all(|a| at[a] >= 0.0 && at[a] < self.cells[a] as f64);
        inside.then(|| at[0] as usize + self.cells[0] * at[1] as usize)
    }

    fn stride(&self) -> usize {
        self.cells[0] + 2
    }

    fn padded(&self, i: usize) -> usize {
        i % self.cells[0] + 1 + self.stride() * (i / self.cells[0] + 1)
    }

    /// Épaisseur d'eau d'une maille, en m.
    pub fn depth(&self, i: usize) -> f64 {
        self.water[self.padded(i)][0]
    }

    /// Hauteur du sol d'une maille, en m.
    pub fn bed(&self, i: usize) -> f64 {
        self.bed[self.padded(i)]
    }

    /// Vitesse de l'eau d'une maille, en m/s ; nulle si elle est sèche.
    pub fn velocity(&self, i: usize) -> [f64; 2] {
        speed(self.water[self.padded(i)])
    }

    /// Première maille mouillée possible selon `x` et `y`, et la première après la dernière.
    pub fn active(&self) -> [[usize; 2]; 2] {
        self.active.map(|corner| corner.map(|k| k - 1))
    }

    /// Volume d'eau sur la grille, en m³.
    pub fn volume(&self) -> f64 {
        // Une somme vide vaut −0.
        let sum = self.rows().fold(0.0, |sum, k| sum + self.water[k][0]);
        sum * self.side * self.side
    }

    /// Eau partie par les bords ouverts, en m³.
    pub fn drained(&self) -> f64 {
        self.drained
    }

    /// Indices des mailles actives.
    fn rows(&self) -> impl Iterator<Item = usize> + use<> {
        let ([low, high], stride) = (self.active, self.stride());
        (low[1]..high[1]).flat_map(move |j| (low[0]..high[0]).map(move |i| i + stride * j))
    }

    /// Verse `volume` (m³) d'eau de vitesse horizontale `velocity` (m/s) dans une maille.
    pub fn pour(&mut self, i: usize, volume: f64, velocity: [f64; 2]) -> Result<(), FluidError> {
        let finite = velocity.iter().all(|u| u.is_finite());
        if i >= self.len() || !(volume.is_finite() && volume >= 0.0 && finite) {
            return Err(FluidError::InvalidInput("eau versée dans une maille"));
        }
        let k = self.padded(i);
        let depth = volume / (self.side * self.side);
        let state = &mut self.water[k];
        state[0] += depth;
        state[1] += depth * velocity[0];
        state[2] += depth * velocity[1];
        self.reach([k % self.stride(), k / self.stride()]);
        Ok(())
    }

    /// Retire toute l'eau de la maille `i` : son volume (m³) et sa vitesse (m/s).
    pub fn take(&mut self, i: usize) -> (f64, [f64; 2]) {
        let velocity = self.velocity(i);
        let k = self.padded(i);
        let depth = std::mem::take(&mut self.water[k])[0];
        (depth * self.side * self.side, velocity)
    }

    /// Étend le rectangle actif à une maille.
    fn reach(&mut self, at: [usize; 2]) {
        let empty = self.is_empty();
        let [low, high] = &mut self.active;
        for a in 0..2 {
            low[a] = if empty { at[a] } else { low[a].min(at[a]) };
            high[a] = if empty {
                at[a] + 1
            } else {
                high[a].max(at[a] + 1)
            };
        }
    }

    /// Change la hauteur du sol (m) de toutes les mailles. L'eau chassée d'une maille qui
    /// monte passe aux plus proches qui ne montent pas ; celle d'une maille qui descend la
    /// suit. Aucune goutte n'est perdue.
    pub fn set_bed(&mut self, bed: &[f64]) -> Result<(), FluidError> {
        if bed.len() != self.len() || bed.iter().any(|z| !z.is_finite()) {
            return Err(FluidError::InvalidInput("une hauteur finie par maille"));
        }
        let mut raised = Vec::new();
        for (i, &z) in bed.iter().enumerate() {
            let k = self.padded(i);
            let rise = z - self.bed[k];
            self.bed[k] = z;
            if rise > 0.0 && self.water[k][0] > 0.0 {
                raised.push((i, rise.min(self.water[k][0])));
            }
        }
        for &(i, moved) in &raised {
            let near = self.shores(i, &raised);
            if near.is_empty() {
                continue;
            }
            let k = self.padded(i);
            let kept = 1.0 - moved / self.water[k][0];
            self.water[k] = self.water[k].map(|v| v * kept);
            for &to in &near {
                let to = self.padded(to);
                self.water[to][0] += moved / near.len() as f64;
                self.reach([to % self.stride(), to / self.stride()]);
            }
        }
        Ok(())
    }

    /// Mailles les plus proches de `i` qui ne montent pas et dont le sol est sous son eau.
    fn shores(&self, i: usize, raised: &[(usize, f64)]) -> Vec<usize> {
        let k = self.padded(i);
        let level = self.bed[k] + self.water[k][0];
        let at = [i % self.cells[0], i / self.cells[0]].map(|c| c as isize);
        for ring in 1..=self.cells[0].max(self.cells[1]) as isize {
            let span = -ring..=ring;
            let near: Vec<usize> = (span.clone())
                .flat_map(|dy| span.clone().map(move |dx| [dx, dy]))
                .filter(|d| d[0].abs().max(d[1].abs()) == ring)
                .filter_map(|d| {
                    let to = [at[0] + d[0], at[1] + d[1]];
                    let inside = (0..2).all(|a| (0..self.cells[a] as isize).contains(&to[a]));
                    inside.then(|| to[0] as usize + self.cells[0] * to[1] as usize)
                })
                .filter(|&j| self.bed(j) < level)
                .filter(|j| raised.binary_search_by_key(j, |(i, _)| *i).is_err())
                .collect();
            if !near.is_empty() {
                return near;
            }
        }
        Vec::new()
    }

    /// Réduit le rectangle actif aux mailles mouillées.
    fn shrink(&mut self) {
        let stride = self.stride();
        let (mut low, mut high) = ([usize::MAX; 2], [0; 2]);
        for k in self.rows() {
            if self.water[k][0] > 0.0 {
                for (a, at) in [k % stride, k / stride].into_iter().enumerate() {
                    low[a] = low[a].min(at);
                    high[a] = high[a].max(at + 1);
                }
            }
        }
        self.active = if high[0] == 0 {
            [[1, 1], [1, 1]]
        } else {
            [low, high]
        };
    }

    /// Étend le rectangle actif d'une maille de chaque côté, où l'eau peut arriver.
    fn grow(&mut self) {
        for a in 0..2 {
            self.active[0][a] = (self.active[0][a] - 1).max(1);
            self.active[1][a] = (self.active[1][a] + 1).min(self.cells[a] + 1);
        }
    }

    /// Avance de `dt` (s), en autant de pas internes qu'il faut ; rend leur nombre.
    pub fn advance(&mut self, dt: f64) -> Result<usize, FluidError> {
        if !positive(dt) {
            return Err(FluidError::InvalidInput("pas strictement positif"));
        }
        let mut left = dt;
        for count in 0..MOST_STEPS {
            if self.is_empty() || left <= 1e-12 * dt {
                return Ok(count);
            }
            let fastest = (self.rows())
                .map(|k| {
                    let [u, v] = speed(self.water[k]);
                    let wave = (self.gravity * self.water[k][0]).sqrt();
                    u.abs().max(v.abs()) + wave
                })
                .fold(0.0, f64::max);
            if !fastest.is_finite() {
                return Err(FluidError::Diverged);
            }
            // Un front sur sol sec va jusqu'à deux fois plus vite que l'onde.
            let limit = COURANT * self.side / fastest.max(1e-9);
            let step = left.min(limit);
            self.substep(step);
            left -= step;
        }
        Err(FluidError::UnstableTimeStep {
            time_step: dt,
            limit: dt - left,
        })
    }

    /// Un pas de Heun, puis le frottement.
    fn substep(&mut self, dt: f64) {
        // Deux passes, et chacune peut gagner une maille.
        self.grow();
        self.grow();
        let ([low, high], stride) = (self.active, self.stride());
        let span = stride * low[1]..stride * high[1];
        let start = self.water[span.clone()].to_vec();
        let mut lost = 0.0;
        for pass in 0..2 {
            lost += 0.5 * self.rate(dt);
            let from = span.start;
            for j in low[1]..high[1] {
                for k in stride * j + low[0]..stride * j + high[0] {
                    let state = &mut self.water[k];
                    for (value, rate) in state.iter_mut().zip(self.rates[k]) {
                        *value += dt * rate;
                    }
                    if pass == 1 {
                        for (value, old) in state.iter_mut().zip(start[k - from]) {
                            *value = 0.5 * (*value + old);
                        }
                    }
                    // Le plus petit négatif vient de l'arrondi seul.
                    state[0] = state[0].max(0.0);
                    if state[0] < DRY {
                        (state[1], state[2]) = (0.0, 0.0);
                    }
                }
            }
        }
        self.drained += lost;
        self.hold_back(dt);
        let [viscosity, friction] = [self.viscosity, self.friction];
        if viscosity > 0.0 || friction > 0.0 {
            for k in self.rows() {
                let state = &mut self.water[k];
                if state[0] >= DRY {
                    let [u, v] = speed(*state);
                    let brake =
                        3.0 * viscosity / (state[0] * state[0]) + friction * u.hypot(v) / state[0];
                    let kept = 1.0 / (1.0 + dt * brake);
                    state[1] *= kept;
                    state[2] *= kept;
                }
            }
        }
        self.shrink();
    }

    /// La tension de surface retient les bords qui avancent sur du sec : `½ g film²` par mètre
    /// de bord, sans jamais les faire reculer.
    fn hold_back(&mut self, dt: f64) {
        if self.film == 0.0 {
            return;
        }
        let most = dt * 0.5 * self.gravity * self.film * self.film / self.side;
        let jumps = [1, self.stride()];
        for k in self.rows() {
            for (axis, jump) in jumps.into_iter().enumerate() {
                let push = self.water[k][1 + axis];
                if push == 0.0 {
                    continue;
                }
                let next = if push > 0.0 { k + jump } else { k - jump };
                if self.water[next][0] < DRY && !self.is_edge(next) {
                    self.water[k][1 + axis] -= push.clamp(-most, most);
                }
            }
        }
    }

    /// Mailles de bord : le miroir d'un mur, ou le vide.
    fn edges(&mut self) {
        let (stride, [nx, ny]) = (self.stride(), self.cells);
        let mut set = |ghost: usize, inner: usize, axis: usize| {
            self.bed[ghost] = self.bed[inner];
            let mut state = self.water[inner];
            state[1 + axis] = -state[1 + axis];
            self.water[ghost] = if self.open { [0.0; 3] } else { state };
        };
        for j in 1..=ny {
            set(stride * j, stride * j + 1, 0);
            set(stride * j + nx + 1, stride * j + nx, 0);
        }
        for i in 1..=nx {
            set(i, i + stride, 1);
            set(i + stride * (ny + 1), i + stride * ny, 1);
        }
    }

    /// Vitesse de variation de chaque maille active ; rend le volume qui sort en `dt`.
    fn rate(&mut self, dt: f64) -> f64 {
        self.edges();
        let ([low, high], stride) = (self.active, self.stride());
        let jumps = [1, stride];
        let mut faces = std::mem::take(&mut self.faces);
        for (axis, faces) in faces.iter_mut().enumerate() {
            let last = [high[0] + usize::from(axis == 0), high[1] + axis];
            let from = stride * low[1];
            let slice = &mut faces[from..stride * last[1]];
            self.compute.for_each_mut_from(HEAVY, slice, |k, face| {
                let k = k + from;
                let i = k % stride;
                if i >= low[0] && i < last[0] {
                    *face = self.flux(k - jumps[axis], k, axis);
                }
            });
        }
        // Une maille ne donne jamais plus que ce qu'elle a.
        let share = dt / self.side;
        for k in self.rows() {
            let out = [
                (0, k, -1.0),
                (0, k + 1, 1.0),
                (1, k, -1.0),
                (1, k + stride, 1.0),
            ];
            let given: f64 = (out.iter())
                .map(|&(a, f, sign)| (sign * faces[a][f].mass).max(0.0))
                .sum();
            let had = self.water[k][0];
            if given * share > had {
                for (a, f, sign) in out {
                    if sign * faces[a][f].mass > 0.0 {
                        faces[a][f].mass *= had / (given * share);
                    }
                }
            }
        }
        let mut rates = std::mem::take(&mut self.rates);
        let from = stride * low[1];
        let slice = &mut rates[from..stride * high[1]];
        self.compute.for_each_mut_from(HEAVY, slice, |k, rate| {
            let k = k + from;
            let i = k % stride;
            if i < low[0] || i >= high[0] {
                return;
            }
            let ([w, e], [s, n]) = (
                [faces[0][k], faces[0][k + 1]],
                [faces[1][k], faces[1][k + stride]],
            );
            let push = |axis: usize| {
                let [a, b] = [-1.0, 1.0].map(|end| self.side_of(k, axis, end));
                -0.5 * self.gravity * (a.depth + b.depth) * (b.bed - a.bed)
            };
            *rate = [
                w.mass - e.mass + s.mass - n.mass,
                w.after - e.before + s.along - n.along + push(0),
                w.along - e.along + s.after - n.before + push(1),
            ]
            .map(|v| v / self.side);
        });
        let mut lost = 0.0;
        if self.open {
            let [nx, ny] = self.cells;
            for j in low[1]..high[1] {
                lost += faces[0][stride * j + nx + 1].mass * f64::from(u8::from(high[0] > nx));
                lost -= faces[0][stride * j + 1].mass * f64::from(u8::from(low[0] == 1));
            }
            for i in low[0]..high[0] {
                lost += faces[1][i + stride * (ny + 1)].mass * f64::from(u8::from(high[1] > ny));
                lost -= faces[1][i + stride].mass * f64::from(u8::from(low[1] == 1));
            }
        }
        (self.faces, self.rates) = (faces, rates);
        lost * dt * self.side
    }

    /// Valeurs de la maille `k` sur son bord `end` (−1 ou 1) selon `axis` : pentes limitées
    /// de la vitesse, de l'épaisseur et du niveau.
    fn side_of(&self, k: usize, axis: usize, end: f64) -> Side {
        let stride = self.stride();
        let jump = [1, stride][axis];
        let at = [k % stride, k / stride][axis];
        let own = self.water[k];
        let velocity = speed(own);
        let plain = Side {
            depth: own[0],
            bed: self.bed[k],
            normal: velocity[axis],
            along: velocity[1 - axis],
        };
        // Au bord et près du sec, sans pente.
        if at == 0 || at == self.cells[axis] + 1 {
            return plain;
        }
        let (before, after) = (self.water[k - jump], self.water[k + jump]);
        if before[0] < DRY || own[0] < DRY || after[0] < DRY {
            return plain;
        }
        let slope = |f: &dyn Fn(usize) -> f64| {
            let here = f(k);
            0.5 * end * minmod(here - f(k - jump), f(k + jump) - here)
        };
        let depth = own[0] + slope(&|k| self.water[k][0]);
        let level = own[0] + self.bed[k] + slope(&|k| self.water[k][0] + self.bed[k]);
        Side {
            depth,
            bed: level - depth,
            normal: plain.normal + slope(&|k| speed(self.water[k])[axis]),
            along: plain.along + slope(&|k| speed(self.water[k])[1 - axis]),
        }
    }

    /// Flux entre deux mailles : reconstruction hydrostatique, puis solveur HLL.
    fn flux(&self, before: usize, after: usize, axis: usize) -> Flux {
        if self.water[before][0] < DRY && self.water[after][0] < DRY {
            return Flux::default();
        }
        let g = self.gravity;
        let (mut l, mut r) = (
            self.side_of(before, axis, 1.0),
            self.side_of(after, axis, -1.0),
        );
        if !self.open {
            // Un mur renvoie exactement ce qui arrive.
            let mirror = |side: Side| Side {
                normal: -side.normal,
                ..side
            };
            if self.is_edge(before) {
                l = mirror(r);
            } else if self.is_edge(after) {
                r = mirror(l);
            }
        }
        let bed = l.bed.max(r.bed);
        let hl = (l.depth + l.bed - bed).max(0.0);
        let hr = (r.depth + r.bed - bed).max(0.0);
        let still = |h: f64| 0.5 * g * h * h;
        let (mass, push, along) =
            if self.held(before, after, hl, l.normal) || self.held(after, before, hr, -r.normal) {
                // Bord de flaque tenu : un mur pour l'eau du seul côté mouillé.
                (0.0, still(hl.max(hr)), 0.0)
            } else {
                hll(g, [hl, l.normal, l.along], [hr, r.normal, r.along])
            };
        Flux {
            mass,
            before: push + still(l.depth) - still(hl),
            after: push + still(r.depth) - still(hr),
            along,
        }
    }

    /// Vrai pour une maille de la rangée de bord.
    fn is_edge(&self, k: usize) -> bool {
        let at = [k % self.stride(), k / self.stride()];
        (0..2).any(|a| at[a] == 0 || at[a] == self.cells[a] + 1)
    }

    /// Vrai si l'eau de `wet`, d'épaisseur `h` au-dessus du seuil et de vitesse `u` vers
    /// `dry`, ne pousse pas assez pour mouiller cette maille sèche.
    fn held(&self, wet: usize, dry: usize, h: f64, u: f64) -> bool {
        let u = u.max(0.0);
        self.film > 0.0
            && !self.is_edge(dry)
            && self.water[dry][0] < DRY
            && self.water[wet][0] >= DRY
            && 0.5 * self.gravity * h * h + h * u * u < 0.5 * self.gravity * self.film * self.film
    }
}

/// Vitesse, bornée quand l'épaisseur tend vers zéro.
fn speed([h, x, y]: State) -> [f64; 2] {
    if h < DRY {
        return [0.0; 2];
    }
    const THIN: f64 = 1e-5;
    let over = 2.0 * h / (h * h + h.max(THIN).powi(2));
    [over * x, over * y]
}

/// Flux HLL de `[h, u, v]` à gauche et à droite : masse, quantité de mouvement normale et
/// tangentielle, celle-ci portée par la masse.
fn hll(g: f64, [hl, ul, vl]: State, [hr, ur, vr]: State) -> (f64, f64, f64) {
    if hl <= 0.0 && hr <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let (cl, cr) = ((g * hl).sqrt(), (g * hr).sqrt());
    let slow = if hl > 0.0 {
        let other = if hr > 0.0 { ur - cr } else { ul - cl };
        (ul - cl).min(other)
    } else {
        ur - 2.0 * cr
    };
    let fast = if hr > 0.0 {
        let other = if hl > 0.0 { ul + cl } else { ur + cr };
        (ur + cr).max(other)
    } else {
        ul + 2.0 * cl
    };
    let (ml, mr) = (hl * ul, hr * ur);
    let (pl, pr) = (ml * ul + 0.5 * g * hl * hl, mr * ur + 0.5 * g * hr * hr);
    let (mass, push) = if slow >= 0.0 {
        (ml, pl)
    } else if fast <= 0.0 {
        (mr, pr)
    } else {
        let mix = |fl: f64, fr: f64, jump: f64| {
            (fast * fl - slow * fr + fast * slow * jump) / (fast - slow)
        };
        (mix(ml, mr, hr - hl), mix(pl, pr, mr - ml))
    };
    (mass, push, mass * if mass > 0.0 { vl } else { vr })
}
