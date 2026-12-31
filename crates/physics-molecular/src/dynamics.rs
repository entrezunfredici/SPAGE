//! La forme au repos, le mouvement des atomes et les fréquences de vibration.

use std::f64::consts::TAU;

use engine_core::{DMat3, DVec3};

use crate::forcefield::{Field, angstroms};
use crate::{ANGSTROM, BOLTZMANN, DALTON, KCAL_PER_MOL, Molecule};

/// Vitesse de la lumière, m/s.
const C: f64 = 299_792_458.0;

/// Cherche la forme d'énergie minimale la plus proche, puis met l'origine au centre de
/// masse. Algorithme FIRE (Bitzek et al., *Phys. Rev. Lett.* 97, 170201, 2006, écrit de
/// mémoire). En cas d'échec, la forme est secouée et la recherche reprend. Rend faux si le
/// critère n'est toujours pas atteint.
pub fn relax(molecule: &mut Molecule) -> bool {
    // Les charges et les formes dépendent de la géométrie : un second tour les refait.
    let first = settle(molecule);
    let second = settle(molecule);
    first || second
}

fn settle(molecule: &mut Molecule) -> bool {
    let field = Field::new(molecule);
    let mut at = angstroms(molecule);
    let mut done = false;
    for attempt in 0..3 {
        if attempt > 0 {
            for (i, x) in at.iter_mut().enumerate() {
                let k = (i + 7 * attempt) as f64;
                *x += 0.4 * DVec3::new((3.0 * k).sin(), (5.0 * k).cos(), (7.0 * k).sin());
            }
        }
        done = descend(&field, &mut at);
        if done {
            break;
        }
    }
    molecule.place(at.iter().map(|&x| x * ANGSTROM));
    molecule.centre();
    done
}

fn descend(field: &Field, at: &mut [DVec3]) -> bool {
    let mut gradient = vec![DVec3::ZERO; at.len()];
    let mut velocity = vec![DVec3::ZERO; at.len()];
    let (mut h, mut mix, mut downhill) = (0.02, 0.1, 0);
    for _ in 0..20_000 {
        field.evaluate(at, &mut gradient);
        let largest = gradient.iter().map(|g| g.length()).fold(0.0, f64::max);
        if largest < 1e-4 {
            return true;
        }
        let power: f64 = velocity
            .iter()
            .zip(&gradient)
            .map(|(v, g)| -v.dot(*g))
            .sum();
        if power > 0.0 {
            let speed = velocity
                .iter()
                .map(|v| v.length_squared())
                .sum::<f64>()
                .sqrt();
            let force = gradient
                .iter()
                .map(|g| g.length_squared())
                .sum::<f64>()
                .sqrt();
            for (v, g) in velocity.iter_mut().zip(&gradient) {
                *v = *v * (1.0 - mix) - *g * (mix * speed / force);
            }
            downhill += 1;
            if downhill > 5 {
                h = (h * 1.1f64).min(0.1);
                mix *= 0.99;
            }
        } else {
            velocity.fill(DVec3::ZERO);
            (h, mix, downhill) = (h * 0.5, 0.1, 0);
        }
        for ((x, v), g) in at.iter_mut().zip(&mut velocity).zip(&gradient) {
            *v -= *g * h;
            // Aucun atome ne saute plus de 0,2 Å.
            *x += (*v * h).clamp_length_max(0.2);
        }
    }
    false
}

/// Les atomes en mouvement : mécanique de Newton, Verlet vitesse, sans frottement ni
/// bain thermique. L'énergie totale se conserve aux erreurs d'intégration près.
#[derive(Debug)]
pub struct Dynamics {
    field: Field,
    positions: Vec<DVec3>,
    velocities: Vec<DVec3>,
    forces: Vec<DVec3>,
    masses: Vec<f64>,
    potential: f64,
    reaction: Option<Reaction>,
}

/// Ce qu'il faut pour que les liaisons cassent et se forment.
#[derive(Debug)]
struct Reaction {
    /// Les liaisons du moment.
    molecule: Molecule,
    /// Température que le bain maintient, K.
    bath: f64,
    broken: u32,
    formed: u32,
    steps: u32,
}

/// Rayon au-delà duquel les morceaux sont renvoyés vers le centre, m, et raideur de ce
/// mur, N/m.
const WALL: f64 = 8.0 * ANGSTROM;
const WALL_STIFFNESS: f64 = 5.0;

impl Dynamics {
    /// Part de la forme donnée, avec des vitesses au hasard (mais reproductibles) sans
    /// translation ni rotation d'ensemble. Partie d'une forme au repos, l'énergie de
    /// mouvement se partage à peu près en deux avec l'énergie potentielle : elle vaut donc
    /// au départ le double de celle de `temperature`, en kelvins.
    pub fn new(molecule: &Molecule, temperature: f64) -> Self {
        let mut molecule = molecule.clone();
        molecule.centre();
        let masses: Vec<f64> = (molecule.atoms().iter())
            .map(|a| a.element.mass * DALTON)
            .collect();
        let mut random = Gaussian(0x2545_F491_4F6C_DD1D);
        let velocities = (masses.iter())
            .map(|m| {
                let spread = (BOLTZMANN / m).sqrt();
                DVec3::new(random.next(), random.next(), random.next()) * spread
            })
            .collect();
        let mut dynamics = Self {
            field: Field::new(&molecule),
            positions: molecule.atoms().iter().map(|a| a.position).collect(),
            velocities,
            forces: vec![DVec3::ZERO; masses.len()],
            masses,
            potential: 0.0,
            reaction: None,
        };
        dynamics.still();
        let now = dynamics.temperature();
        let scale = if now > 0.0 {
            (2.0 * temperature.max(0.0) / now).sqrt()
        } else {
            0.0
        };
        dynamics.velocities.iter_mut().for_each(|v| *v *= scale);
        dynamics.update();
        dynamics
    }

    /// Mouvement **réactif** à la température `temperature` (K), tenue par un bain qui
    /// ajuste les vitesses : les liaisons suivent une loi de Morse et cassent quand elles
    /// ont reçu l'essentiel de leur énergie ; des atomes qui ont une liaison libre et se
    /// rencontrent se lient.
    ///
    /// C'est un modèle grossier des réactions : seules la rupture d'une liaison et la
    /// recombinaison de radicaux existent ; une attaque d'un radical sur une molécule
    /// entière n'est pas suivie, et l'énergie saute quand les liaisons changent.
    pub fn reactive(molecule: &Molecule, temperature: f64) -> Self {
        let mut dynamics = Self::new(molecule, 0.5 * temperature);
        let mut molecule = molecule.clone();
        molecule.centre();
        dynamics.field = Field::with(&molecule, true);
        dynamics.reaction = Some(Reaction {
            molecule,
            bath: temperature,
            broken: 0,
            formed: 0,
            steps: 0,
        });
        dynamics.update();
        dynamics
    }

    /// Les liaisons du moment, en mouvement réactif.
    pub fn molecule(&self) -> Option<&Molecule> {
        self.reaction.as_ref().map(|r| &r.molecule)
    }

    /// Liaisons cassées et formées depuis le départ.
    pub fn reactions(&self) -> (u32, u32) {
        self.reaction
            .as_ref()
            .map_or((0, 0), |r| (r.broken, r.formed))
    }

    /// Positions des atomes, m.
    pub fn positions(&self) -> &[DVec3] {
        &self.positions
    }

    /// Avance d'un pas, s. Au-delà d'environ 0,5 fs les liaisons avec l'hydrogène sont
    /// mal suivies.
    pub fn step(&mut self, h: f64) {
        self.kick(0.5 * h);
        for (x, v) in self.positions.iter_mut().zip(&self.velocities) {
            *x += *v * h;
        }
        self.update();
        self.kick(0.5 * h);
        if self.reaction.is_some() {
            self.bathe(h);
            self.react();
        }
    }

    /// Thermostat de Berendsen, temps de relaxation 100 fs.
    fn bathe(&mut self, h: f64) {
        let Some(reaction) = &self.reaction else {
            return;
        };
        let now = self.temperature();
        if now > 0.0 {
            let ratio = reaction.bath / now;
            let scale = (1.0 + h / 1e-13 * (ratio - 1.0)).clamp(0.81, 1.21).sqrt();
            self.velocities.iter_mut().for_each(|v| *v *= scale);
        }
    }

    /// Casse et forme des liaisons, tous les dix pas.
    fn react(&mut self) {
        let Some(reaction) = &mut self.reaction else {
            return;
        };
        reaction.steps += 1;
        if !reaction.steps.is_multiple_of(10) {
            return;
        }
        let at = &self.positions;
        let molecule = &mut reaction.molecule;
        molecule.place(at.iter().copied());
        let mut changed = false;
        for bond in molecule.bonds().to_vec() {
            // À `α (r − r0) = 3`, la liaison a reçu 90 % de son énergie.
            let Some(limit) = self.field.breaking_length(bond.a, bond.b) else {
                continue;
            };
            if at[bond.a].distance(at[bond.b]) <= limit * ANGSTROM {
                continue;
            }
            molecule.unbond(bond.a, bond.b);
            if bond.order > 1 {
                // Seule une des liaisons de la paire cède.
                let _ = molecule.bond(bond.a, bond.b, bond.order - 1);
            }
            reaction.broken += 1;
            changed = true;
        }
        for i in 0..at.len() {
            for j in i + 1..at.len() {
                if molecule.free_valence(i) == 0 || molecule.free_valence(j) == 0 {
                    continue;
                }
                let order = molecule.neighbours(i).find(|n| n.0 == j).map_or(0, |n| n.1);
                let near = self.field.reach(i) + self.field.reach(j);
                if order < 3
                    && at[i].distance(at[j]) < 1.15 * near * ANGSTROM
                    && molecule.bond(i, j, order + 1).is_ok()
                {
                    reaction.formed += 1;
                    changed = true;
                }
            }
        }
        if changed {
            self.field = Field::with(molecule, true);
            self.update();
        }
    }

    /// Énergie potentielle, J.
    pub fn potential(&self) -> f64 {
        self.potential
    }

    /// Énergie de mouvement, J.
    pub fn kinetic(&self) -> f64 {
        (self.velocities.iter().zip(&self.masses))
            .map(|(v, m)| 0.5 * m * v.length_squared())
            .sum()
    }

    /// Température instantanée, K : `2 E / (n k)`, avec `n = 3 N − 6` degrés de liberté.
    pub fn temperature(&self) -> f64 {
        let atoms = self.masses.len();
        let freedoms = match atoms {
            0 | 1 => return 0.0,
            2 => 1,
            _ => 3 * atoms - 6,
        };
        2.0 * self.kinetic() / (freedoms as f64 * BOLTZMANN)
    }

    fn kick(&mut self, h: f64) {
        for ((v, f), m) in self
            .velocities
            .iter_mut()
            .zip(&self.forces)
            .zip(&self.masses)
        {
            *v += *f * (h / m);
        }
    }

    fn update(&mut self) {
        let at: Vec<DVec3> = self.positions.iter().map(|&x| x / ANGSTROM).collect();
        let parts = self.field.evaluate(&at, &mut self.forces);
        self.potential = parts.iter().sum::<f64>() * KCAL_PER_MOL;
        let scale = -KCAL_PER_MOL / ANGSTROM;
        self.forces.iter_mut().for_each(|f| *f *= scale);
        if self.reaction.is_some() {
            for (f, x) in self.forces.iter_mut().zip(&self.positions) {
                let out = x.length() - WALL;
                if out > 0.0 {
                    *f -= x.normalize() * (WALL_STIFFNESS * out);
                    self.potential += 0.5 * WALL_STIFFNESS * out * out;
                }
            }
        }
    }

    /// Retire la translation et la rotation d'ensemble (origine au centre de masse).
    fn still(&mut self) {
        let total: f64 = self.masses.iter().sum();
        let drift: DVec3 = (self.velocities.iter().zip(&self.masses))
            .map(|(v, m)| *v * (m / total))
            .sum();
        self.velocities.iter_mut().for_each(|v| *v -= drift);
        let mut momentum = DVec3::ZERO;
        let mut inertia = DMat3::ZERO;
        for ((x, v), m) in self
            .positions
            .iter()
            .zip(&self.velocities)
            .zip(&self.masses)
        {
            // En ångströms, pour que le déterminant reste loin du zéro machine.
            let r = *x / ANGSTROM;
            momentum += *m * r.cross(*v);
            let outer = DMat3::from_cols(r * r.x, r * r.y, r * r.z);
            inertia += (DMat3::IDENTITY * r.length_squared() - outer) * *m;
        }
        let trace = inertia.x_axis.x + inertia.y_axis.y + inertia.z_axis.z;
        if trace <= 0.0 {
            return;
        }
        // Une molécule droite n'a pas d'inertie autour d'elle-même : on la régularise.
        let omega = (inertia * (1.0 / trace) + DMat3::IDENTITY * 1e-9).inverse() * momentum / trace;
        for (v, x) in self.velocities.iter_mut().zip(&self.positions) {
            *v -= omega.cross(*x / ANGSTROM);
        }
    }
}

/// Nombres d'une loi normale, toujours les mêmes d'un lancement à l'autre.
struct Gaussian(u64);

impl Gaussian {
    fn uniform(&mut self) -> f64 {
        // xorshift64
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) + 1) as f64 / (1u64 << 53) as f64
    }

    fn next(&mut self) -> f64 {
        // Box-Muller.
        (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
    }
}

/// Fréquences des vibrations autour d'une forme au repos, en nombres d'onde (cm⁻¹),
/// croissantes. Approximation harmonique : dérivées secondes par différences finies,
/// pondérées par les masses. Une valeur négative signale une forme instable.
///
/// Les six mouvements d'ensemble (cinq si la molécule est droite) sont écartés.
pub fn frequencies(molecule: &Molecule) -> Vec<f64> {
    let field = Field::new(molecule);
    let at = angstroms(molecule);
    let count = at.len();
    if count < 2 {
        return Vec::new();
    }
    let size = 3 * count;
    let weight: Vec<f64> = (molecule.atoms().iter())
        .map(|a| (a.element.mass * DALTON).sqrt())
        .collect();
    let mut matrix = vec![0.0; size * size];
    let nudge = 1e-4;
    let mut high = vec![DVec3::ZERO; count];
    let mut low = high.clone();
    for row in 0..size {
        let mut moved = at.clone();
        moved[row / 3][row % 3] += nudge;
        field.evaluate(&moved, &mut high);
        moved[row / 3][row % 3] -= 2.0 * nudge;
        field.evaluate(&moved, &mut low);
        for column in 0..size {
            let second =
                (high[column / 3][column % 3] - low[column / 3][column % 3]) / (2.0 * nudge);
            // kcal/mol/Å² vers N/m, puis divisé par les masses : ω² en s⁻².
            matrix[row * size + column] = second * KCAL_PER_MOL
                / (ANGSTROM * ANGSTROM)
                / (weight[row / 3] * weight[column / 3]);
        }
    }
    let mut squared = eigenvalues(&mut matrix, size);
    // Droite si tous les atomes sont alignés sur le premier axe.
    let axis = (at[1] - at[0]).normalize();
    let straight = at.iter().all(|&x| (x - at[0]).cross(axis).length() < 0.02);
    squared.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    let rigid = if straight { 5 } else { 6 };
    let mut waves: Vec<f64> = (squared.into_iter().skip(rigid))
        .map(|w2| w2.signum() * w2.abs().sqrt() / (TAU * C * 100.0))
        .collect();
    waves.sort_by(f64::total_cmp);
    waves
}

/// Valeurs propres d'une matrice symétrique, par rotations de Jacobi.
fn eigenvalues(a: &mut [f64], n: usize) -> Vec<f64> {
    let norm: f64 = a.iter().map(|x| x * x).sum();
    for _ in 0..30 {
        let off: f64 = (0..n)
            .flat_map(|p| (p + 1..n).map(move |q| p * n + q))
            .map(|i| a[i] * a[i])
            .sum();
        if off <= 1e-24 * norm {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let pq = a[p * n + q];
                if pq == 0.0 {
                    continue;
                }
                let theta = (a[q * n + q] - a[p * n + p]) / (2.0 * pq);
                let t = theta.signum() / (theta.abs() + theta.hypot(1.0));
                let c = 1.0 / t.hypot(1.0);
                let s = t * c;
                for k in 0..n {
                    let (x, y) = (a[k * n + p], a[k * n + q]);
                    a[k * n + p] = c * x - s * y;
                    a[k * n + q] = s * x + c * y;
                }
                for k in 0..n {
                    let (x, y) = (a[p * n + k], a[q * n + k]);
                    a[p * n + k] = c * x - s * y;
                    a[q * n + k] = s * x + c * y;
                }
            }
        }
    }
    (0..n).map(|i| a[i * n + i]).collect()
}
