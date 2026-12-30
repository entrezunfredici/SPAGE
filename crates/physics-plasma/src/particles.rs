//! Plasma **simulé particule par particule** (méthode « particle-in-cell ») à une
//! dimension, électrostatique, périodique : des électrons devant un fond d'ions
//! immobiles. Chaque particule dépose sa charge sur la grille, l'équation de Gauss
//! donne le champ, le champ pousse les particules (saute-mouton).
//!
//! Unités réduites : le temps en `1/ω_p`, la longueur en `v/ω_p` pour une vitesse
//! `v` de référence. Birdsall et Langdon, *Plasma Physics via Computer Simulation*.

/// Des électrons dans une boîte périodique.
#[derive(Debug, Clone, PartialEq)]
pub struct Beams {
    /// Longueur de la boîte.
    pub length: f64,
    /// Positions dans `[0, length[`.
    pub positions: Vec<f64>,
    /// Vitesses, au demi-pas en arrière des positions.
    pub velocities: Vec<f64>,
    /// Champ électrique aux nœuds de la grille.
    pub field: Vec<f64>,
}

impl Beams {
    /// `count` électrons en deux faisceaux de vitesses `±speed` (`speed = 0` : un
    /// plasma froid au repos), dont les positions sont déplacées de `shake` en
    /// sinusoïde sur la longueur de la boîte. `speed = 0` donne à tous le même
    /// déplacement.
    pub fn new(count: usize, cells: usize, length: f64, speed: f64, shake: f64) -> Self {
        let cold = speed == 0.0;
        let mut positions = Vec::with_capacity(count);
        let mut velocities = Vec::with_capacity(count);
        for i in 0..count {
            // Les deux faisceaux sont rangés l'un sur l'autre : pas de charge au
            // départ, sinon celle de la perturbation.
            let (rank, total, sign) = if cold {
                (i, count, 0.0)
            } else {
                let sign = if i % 2 == 0 { 1.0 } else { -1.0 };
                (i / 2, count.div_ceil(2), sign)
            };
            let x = (rank as f64 + 0.5) / total as f64 * length;
            let k = std::f64::consts::TAU / length;
            positions.push((x + shake * (k * x).sin()).rem_euclid(length));
            velocities.push(sign * speed);
        }
        let mut beams = Self {
            length,
            positions,
            velocities,
            field: vec![0.0; cells.max(2)],
        };
        beams.solve();
        beams
    }

    /// Les deux nœuds qui entourent `x`, et la part du second.
    fn around(&self, x: f64) -> (usize, usize, f64) {
        let cells = self.field.len();
        let at = x / self.length * cells as f64;
        let low = at.floor();
        let first = (low as usize).min(cells - 1);
        (first, (first + 1) % cells, at - low)
    }

    /// Champ d'après la charge : `dE/dx = 1 − n_e`, de moyenne nulle.
    fn solve(&mut self) {
        let cells = self.field.len();
        let mut density = vec![0.0; cells];
        let share = cells as f64 / self.positions.len().max(1) as f64;
        for &x in &self.positions {
            let (a, b, part) = self.around(x);
            density[a] += share * (1.0 - part);
            density[b] += share * part;
        }
        let dx = self.length / cells as f64;
        // Champ aux milieux des mailles, puis ramené aux nœuds.
        let mut running = 0.0;
        let half: Vec<f64> = (density.iter())
            .map(|n| {
                running += (1.0 - n) * dx;
                running
            })
            .collect();
        let mean = half.iter().sum::<f64>() / cells as f64;
        for i in 0..cells {
            self.field[i] = 0.5 * (half[i] + half[(i + cells - 1) % cells]) - mean;
        }
    }

    /// Avance de `dt`. Charge d'un électron négative, masse unité.
    pub fn step(&mut self, dt: f64) {
        for i in 0..self.positions.len() {
            let (a, b, part) = self.around(self.positions[i]);
            let field = self.field[a] * (1.0 - part) + self.field[b] * part;
            self.velocities[i] -= field * dt;
            self.positions[i] =
                (self.positions[i] + self.velocities[i] * dt).rem_euclid(self.length);
        }
        self.solve();
    }

    /// Énergie du champ par unité de longueur.
    pub fn field_energy(&self) -> f64 {
        0.5 * self.field.iter().map(|e| e * e).sum::<f64>() / self.field.len() as f64
    }

    /// Énergie cinétique par unité de longueur (densité 1).
    pub fn kinetic_energy(&self) -> f64 {
        0.5 * self.velocities.iter().map(|v| v * v).sum::<f64>()
            / self.velocities.len().max(1) as f64
    }
}
