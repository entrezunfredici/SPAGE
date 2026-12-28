//! Ébullition d'un liquide à surface libre. Voir
//! `.agents/knowledge/physics/thermodynamics/boiling-liquid.md`.

use physics_thermal::Vaporization;

use crate::{
    interface::NEGLIGIBLE,
    melt::Warmth,
    surface::{FreeSurfaceFlow, HEAVY, State},
};

/// Fraction de vapeur la plus grande vue par le mouvement : au-delà, ce n'est plus un
/// liquide avec des bulles.
pub(crate) const MOST_VOID: f64 = 0.5;

/// Part du contenu d'une maille que la vapeur parcourt au plus en un sous-pas.
const LARGEST_OUTFLOW: f64 = 0.5;

/// Part libre sous laquelle une maille, couverte par un corps, ne bout pas.
const COVERED: f64 = 0.1;

/// Ébullition d'un liquide, et tension de surface (N/m) qui fixe la vitesse des bulles.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Boiling {
    pub(crate) vaporization: Vaporization,
    pub(crate) tension: f64,
}

impl Boiling {
    /// Vitesse (m/s) des bulles par rapport au mélange, sous la pesanteur `gravity`
    /// (régime agité d'Ishii).
    fn rise(&self, gravity: f64, density: f64) -> f64 {
        let vapor = (self.vaporization).vapor_density(self.vaporization.pressure());
        let lift = self.tension * gravity * (density - vapor) / (density * density);
        2f64.sqrt() * lift.max(0.0).powf(0.25)
    }
}

impl Warmth {
    /// Part du volume `cell` (m³) de la maille `i` prise par la vapeur.
    pub(crate) fn void(&self, i: usize, cell: f64) -> f64 {
        self.heat.boiling.map_or(0.0, |boiling| {
            let vaporization = boiling.vaporization;
            self.vapor[i] / (vaporization.vapor_density(vaporization.pressure()) * cell)
        })
    }

    /// Chaleur d'ébullition que porte la vapeur, en J.
    pub(crate) fn latent(&self) -> f64 {
        self.heat.boiling.map_or(0.0, |boiling| {
            boiling.vaporization.heat() * self.vapor.iter().sum::<f64>()
        })
    }
}

impl FreeSurfaceFlow {
    /// Fait monter la vapeur pendant `dt`, puis bouillir le liquide trop chaud et se
    /// condenser la vapeur dans le liquide trop froid.
    pub(crate) fn boil(&self, state: &mut State, dt: f64) {
        let Some(mut warmth) = state.warmth.take() else {
            return;
        };
        if let Some(boiling) = warmth.heat.boiling {
            let escaped = self.lift(state, &mut warmth, &boiling, dt);
            self.change(state, &mut warmth, &boiling);
            if escaped > 0.0 {
                self.release(state, &mut warmth, &boiling, escaped);
            }
        }
        state.warmth = Some(warmth);
    }

    /// Axe de la pesanteur, et sens dans lequel les bulles montent.
    pub(crate) fn upward(&self) -> (usize, f64) {
        let g = self.gravity;
        let axis = (0..3).fold(0, |b, a| if g[a].abs() > g[b].abs() { a } else { b });
        (axis, -g[axis].signum())
    }

    /// Déplace la vapeur avec le liquide et vers le haut ; rend la masse sortie (kg).
    fn lift(&self, state: &State, warmth: &mut Warmth, boiling: &Boiling, dt: f64) -> f64 {
        let (grid, c, n) = (&self.grid, &state.fraction, self.grid.len());
        let mut escaped = 0.0;
        for (vapor, _) in warmth.vapor.iter_mut().zip(c).filter(|(_, c)| **c <= 0.5) {
            escaped += std::mem::take(vapor);
        }
        if warmth.vapor.iter().all(|v| *v == 0.0) {
            return escaped;
        }
        let (up, sense) = self.upward();
        let rise = boiling.rise(self.gravity[up].abs(), self.density);
        let cell = grid.cell_volume();
        // La vapeur monte à l'aise dans une maille pleine, plus vite si elle en prend la
        // place au liquide, qui redescend.
        let speed = |warmth: &Warmth, a: usize, i: usize, donor: usize| {
            let own = if a == up {
                sense * rise / (1.0 - warmth.void(donor, cell).min(MOST_VOID))
            } else {
                0.0
            };
            state.carrier[a][i] + own
        };
        let fastest: f64 = (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .map(|a| {
                let liquid = (0..n)
                    .filter(|&i| c[i] > 0.5)
                    .fold(0.0, |m: f64, i| m.max(state.carrier[a][i].abs()));
                let own = if a == up {
                    rise / (1.0 - MOST_VOID)
                } else {
                    0.0
                };
                2.0 * (liquid + own) / grid.spacing[a]
            })
            .sum();
        let steps = (fastest * dt / LARGEST_OUTFLOW).ceil().max(1.0) as usize;
        let part = dt / steps as f64;
        for _ in 0..steps {
            // Débit à la face basse de chaque maille, positif vers les grandes coordonnées.
            let flows: [Vec<f64>; 3] = std::array::from_fn(|a| {
                if grid.is_invariant(a) {
                    return vec![0.0; n];
                }
                self.compute.map_from(HEAVY, n, |i| {
                    let Some(j) = grid.neighbor(i, a, false) else {
                        return 0.0;
                    };
                    let forward = speed(warmth, a, i, j).max(0.0) * warmth.vapor[j];
                    let backward = speed(warmth, a, i, i).min(0.0) * warmth.vapor[i];
                    part * (forward + backward) / grid.spacing[a]
                })
            });
            for (a, flows) in flows.iter().enumerate() {
                for (i, flow) in flows.iter().enumerate().filter(|(_, f)| **f != 0.0) {
                    let Some(j) = grid.neighbor(i, a, false) else {
                        continue;
                    };
                    warmth.vapor[i] += flow;
                    warmth.vapor[j] -= flow;
                }
            }
            for (vapor, _) in warmth.vapor.iter_mut().zip(c).filter(|(_, c)| **c <= 0.5) {
                escaped += std::mem::take(vapor);
            }
        }
        escaped
    }

    /// Ramène chaque maille à l'équilibre entre liquide et vapeur, sous la pression de la
    /// profondeur : les vagues et le mouvement n'y changent rien.
    fn change(&self, state: &State, warmth: &mut Warmth, boiling: &Boiling) {
        let (grid, c) = (&self.grid, &state.fraction);
        let (up, sense) = self.upward();
        let (h, count) = (grid.spacing[up], grid.cells()[up]);
        // Hauteur moyenne de liquide, comptée depuis le fond.
        let level = c.iter().sum::<f64>() * h * count as f64 / grid.len() as f64;
        let vaporization = boiling.vaporization;
        let steady: Vec<f64> = (0..count)
            .map(|k| {
                let from = if sense > 0.0 { k } else { count - 1 - k };
                let depth = (level - (from as f64 + 0.5) * h).max(0.0);
                let weight = self.density * self.gravity[up].abs();
                let boils = vaporization.temperature(vaporization.pressure() + weight * depth);
                warmth.heat.melting.energy(boils)
            })
            .collect();
        let full = self.density * grid.cell_volume();
        for i in 0..grid.len() {
            let open = state.open.get(i).copied().unwrap_or(1.0);
            if c[i] <= NEGLIGIBLE || open < COVERED {
                continue;
            }
            let mass = full * c[i] * open;
            let extra = warmth.energy[i] - steady[grid.coordinates(i)[up]];
            // Négative, la vapeur se condense, tant qu'il y en a.
            let made = (mass * extra / vaporization.heat()).max(-warmth.vapor[i]);
            warmth.vapor[i] += made;
            warmth.energy[i] -= made * vaporization.heat() / mass;
        }
    }

    /// Retire du liquide la vapeur sortie (kg) : le niveau baisse.
    fn release(&self, state: &mut State, warmth: &mut Warmth, boiling: &Boiling, escaped: f64) {
        let full = self.density * self.grid.cell_volume();
        let latent = escaped * boiling.vaporization.heat();
        warmth.evaporated += escaped;
        let lost = if let Some(volume) = state.volume.filter(|_| !state.bodies.is_empty()) {
            // Le niveau et la chaleur se corrigent au prochain pas, autour des corps.
            state.volume = Some(volume - escaped / full);
            let c = &state.fraction;
            let cut = (0..c.len()).filter(|&i| c[i].min(1.0 - c[i]) > NEGLIGIBLE);
            let surface = warmth.mean(c, cut).unwrap_or(0.0);
            latent + escaped * surface
        } else {
            let before = self.heat_of(state, warmth);
            let open = vec![1.0; state.fraction.len()];
            let volume = self.free_volume(&state.fraction, &open) - escaped / full;
            self.restore_volume(&mut state.fraction, &open, volume);
            latent + before - self.heat_of(state, warmth)
        };
        if let Some(due) = &mut warmth.due {
            *due -= lost;
        }
        warmth.received -= lost;
    }
}
