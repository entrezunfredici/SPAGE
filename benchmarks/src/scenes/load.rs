//! Test de charge : beaucoup d'objets et d'événements à la fois, avec les
//! réglages du jeu au cran 3 (contacts interactifs, sommeil, sans mode éco).
//!
//! La scène grandit avec le nombre de corps :
//! - des **grappes** de 64 cubes et boules, lâchées de travers, qui tombent et
//!   s'entassent ;
//! - des **projectiles** (un corps sur 50) lancés vers les grappes voisines ;
//! - des **barres d'acier** encastrées, chauffées à leur pied, que tord une
//!   charge variable au bout libre : flexion, conduction, dilatation et chaleur
//!   produite par la déformation. Elles avancent en parallèle.
//!
//! Les barres ne sont **pas** frappées par des corps : le couplage d'un bloc
//! d'acier avec une barre d'acier aboutit depuis la factorisation directe, mais
//! coûte encore 60 à 120 ms par pas au repos (point fixe de 15 à 25 passes ; voir
//! la fiche des solides déformables).
//!
//! Ce qui est vérifié : aucun pas n'échoue, aucune valeur n'est infinie, aucun
//! corps ne traverse le sol, l'énergie des corps ne croît pas, les températures
//! restent entre celle de l'air et celle du pied chauffé.

use std::sync::Arc;
use std::time::Instant;

use engine_core::{Collider, Sphere};
use physics_deformable::Thermal;

use super::*;

/// Corps par grappe : 4 × 4 × 4.
const CLUSTER: usize = 4;
/// Distance entre deux grappes (m).
const SPACING: f64 = 3.0;
/// Un corps sur `THROWN` est lancé.
const THROWN: usize = 50;
/// Température de l'air et du départ (K).
const AIR: f64 = 300.0;
/// Température du pied chauffé des barres (K), atteinte en `RAMP` (s).
const HEATED: f64 = 700.0;
const RAMP: f64 = 1.0;
/// Barre : longueur, côté de la section (m), et découpage.
const BAR: DVec3 = DVec3::new(2.0, 0.03, 0.03);
const BAR_DIVISIONS: (usize, usize, usize) = (20, 2, 2);
/// Hauteur de l'encastrement (m).
const BAR_HEIGHT: f64 = 1.5;
/// Charge au bout libre (N) : moyenne et amplitude, période (s).
const TIP_LOAD: (f64, f64, f64) = (150.0, 100.0, 0.5);

/// Acier : `E = 210 GPa`, `ν = 0,3`, `ρ = 7800`, `k = 50`, `c = 500`, `α = 1,2e-5`.
fn steel() -> Rubber {
    Rubber::new(210e9, 0.3, 7800.0)
        .unwrap()
        .with_thermal(Thermal::new(50.0, 500.0, 1.2e-5).unwrap())
}

fn ball(radius: f64) -> Collider {
    Collider::new(Arc::new(Sphere::new(radius).unwrap()), 0.0)
        .and_then(|c| c.with_friction(FRICTION))
        .unwrap()
}

fn moving(
    simulation: &mut Simulation,
    collider: &Collider,
    at: DVec3,
    velocity: DVec3,
    mass: f64,
) -> BodyId {
    let body = Particle::new(Position(at), Velocity(velocity), Mass(mass)).unwrap();
    let id = simulation.add_body(body, Vec::new()).unwrap();
    simulation.set_collider(id, collider.clone()).unwrap();
    id
}

/// Barre encastrée et chauffée à son pied, chargée au bout libre.
pub struct Bar {
    solid: Solid,
    state: State,
    /// Poids de chaque sommet (N).
    weights: Vec<DVec3>,
    fixed: Vec<(usize, [bool; 3])>,
    /// Sommets du bout libre, qui portent la charge.
    tip: Vec<usize>,
    temperatures: Vec<f64>,
    /// Sommets du pied : bloqués, et tenus à la température de la chauffe.
    heated: Vec<(usize, f64)>,
    /// Hauteur du bout libre au repos (m).
    rest_tip: f64,
    time: f64,
}

impl Bar {
    fn new(compute: &Compute, origin: DVec3) -> Self {
        let block = TetMesh::block(BAR, BAR_DIVISIONS).unwrap();
        let rest: Vec<DVec3> = block.rest().iter().map(|p| *p + origin).collect();
        let mesh = TetMesh::new(rest.clone(), block.tets().to_vec()).unwrap();
        let solid = Solid::new(mesh, steel()).with_compute(compute.clone());
        let state = solid.rest_state();
        let weights = solid
            .masses()
            .iter()
            .map(|m| DVec3::Z * -EARTH_GRAVITY * *m)
            .collect();
        let near = |x: f64| -> Vec<usize> {
            (0..rest.len())
                .filter(|&i| (rest[i].x - x).abs() < 1e-9)
                .collect()
        };
        let foot = near(origin.x);
        let tip = near(origin.x + BAR.x);
        Self {
            fixed: foot.iter().map(|&i| (i, [true; 3])).collect(),
            heated: foot.iter().map(|&i| (i, HEATED)).collect(),
            rest_tip: rest[tip[0]].z,
            temperatures: vec![AIR; rest.len()],
            solid,
            state,
            weights,
            tip,
            time: 0.0,
        }
    }

    /// Un pas mécanique puis thermique.
    fn advance(&mut self) -> Result<(), String> {
        let (mean, swing, period) = TIP_LOAD;
        let push = mean + swing * (std::f64::consts::TAU * self.time / period).sin();
        let mut loads = self.weights.clone();
        for &i in &self.tip {
            loads[i].z -= push / self.tip.len() as f64;
        }
        let before = self.state.clone();
        let scheme = Scheme::BackwardEuler;
        self.solid
            .step(&mut self.state, &loads, &self.fixed, STEP, scheme)
            .map_err(|e| format!("{e:?}"))?;
        let heat = self
            .solid
            .mechanical_heat(&before, &self.state, &self.temperatures, AIR, STEP, scheme)
            .map_err(|e| format!("{e:?}"))?;
        let foot = AIR + (HEATED - AIR) * ((self.time + STEP) / RAMP).min(1.0);
        for held in &mut self.heated {
            held.1 = foot;
        }
        self.solid
            .heat_step(&mut self.temperatures, AIR, &heat, &self.heated, STEP)
            .map_err(|e| format!("{e:?}"))?;
        self.time += STEP;
        Ok(())
    }

    /// Flèche du bout libre (m), positive vers le bas.
    pub fn deflection(&self) -> f64 {
        self.rest_tip - self.state.positions[self.tip[0]].z
    }
}

/// La scène de charge.
pub struct Load {
    pub rigid: Rigid,
    pub bars: Vec<Bar>,
}

/// Bilan d'une série de pas, lu par son affichage.
#[derive(Debug, Clone, Copy)]
#[expect(dead_code, reason = "champs lus par l'affichage `{:#?}`")]
pub struct Report {
    pub bodies: usize,
    pub bars: usize,
    pub steps: usize,
    /// Temps de calcul par pas (ms) : médiane, pire, total (s).
    pub median: f64,
    pub worst: f64,
    pub total: f64,
    /// Dont les barres, au total (s).
    pub heat: f64,
    pub unconverged: u64,
    /// Corps endormis à la fin.
    pub asleep: usize,
    /// Plus bas centre de corps (m) et plus grande vitesse (m/s) à la fin.
    pub lowest: f64,
    pub fastest: f64,
    /// Énergie mécanique des corps : départ et fin (J).
    pub energy: (f64, f64),
    /// Plus grand recouvrement relevé (m).
    pub overlap: f64,
    /// Températures extrêmes des barres (K) et plus grande flèche (m).
    pub coldest: f64,
    pub hottest: f64,
    pub deflection: f64,
    /// Dilatation moyenne de la barre la plus chaude : longueur gagnée (m).
    pub expansion: f64,
}

impl Load {
    /// Environ `count` corps, en grappes de 64, plus les barres et leurs blocs.
    pub fn new(compute: &Compute, count: usize, seed: u64) -> Self {
        // Intégrateur du jeu (`apps/sandbox/src/scene.rs`).
        let mut simulation = ground(compute).with_integrator(Integrator::SemiImplicitEuler);
        // Cran 3 du jeu, sans mode éco : `apps/sandbox/src/settings.rs`.
        simulation.set_contact_effort(INTERACTIVE, 60, 1e-5);
        simulation.use_sleeping();
        let per_cluster = CLUSTER.pow(3);
        let clusters = count.div_ceil(per_cluster);
        let side = (clusters as f64).sqrt().ceil() as usize;
        let (box_collider, ball_collider) = (cube(0.1), ball(0.1));
        let mut seed = seed;
        let mut index = 0;
        for cluster in 0..clusters {
            let centre = DVec3::new(
                (cluster % side) as f64 * SPACING,
                (cluster / side) as f64 * SPACING,
                0.0,
            );
            let lift = 0.2 + uniform(&mut seed);
            for k in 0..per_cluster {
                let (i, j, l) = (k % CLUSTER, (k / CLUSTER) % CLUSTER, k / CLUSTER.pow(2));
                // 0,36 m : plus que la diagonale d'un cube, pas de recouvrement au départ.
                let at = centre
                    + DVec3::new(
                        (i as f64 - 1.5) * 0.36,
                        (j as f64 - 1.5) * 0.36,
                        lift + l as f64 * 0.36,
                    );
                let velocity = if index % THROWN == 0 {
                    let heading = std::f64::consts::TAU * uniform(&mut seed);
                    DVec3::new(5.0 * heading.cos(), 5.0 * heading.sin(), 3.0)
                } else {
                    DVec3::ZERO
                };
                if k % 2 == 0 {
                    let id = moving(&mut simulation, &box_collider, at, velocity, 8.0);
                    let angles = [(); 3].map(|()| uniform(&mut seed) - 0.5);
                    let tilt = DQuat::from_euler(EulerRot::XYZ, angles[0], angles[1], angles[2]);
                    simulation.set_rotation(id, tilt, DVec3::ZERO).unwrap();
                } else {
                    moving(&mut simulation, &ball_collider, at, velocity, 4.2);
                }
                index += 1;
            }
        }
        // Une barre pour 10 000 corps, de 4 à 16, sur une ligne à part. Chacune
        // calcule seule : les barres se partagent les cœurs.
        let bars = (count / 10_000).clamp(4, 16);
        let bars = (0..bars)
            .map(|b| {
                let origin = DVec3::new(b as f64 * SPACING, -2.0 * SPACING, BAR_HEIGHT);
                Bar::new(&Compute::serial(), origin)
            })
            .collect();
        Self {
            rigid: Rigid::new(simulation),
            bars,
        }
    }

    /// Un pas : les corps, puis les barres en parallèle. Retourne le temps des
    /// barres (s).
    pub fn advance(&mut self) -> Result<f64, String> {
        self.rigid.simulation.advance().map_err(|e| e.to_string())?;
        let start = Instant::now();
        std::thread::scope(|scope| {
            let running: Vec<_> = self
                .bars
                .iter_mut()
                .map(|bar| scope.spawn(move || bar.advance()))
                .collect();
            running.into_iter().enumerate().try_for_each(|(k, run)| {
                run.join()
                    .map_err(|_| format!("barre {k} : panique"))?
                    .map_err(|e| format!("barre {k} : {e}"))
            })
        })?;
        Ok(start.elapsed().as_secs_f64())
    }

    /// Fait `steps` pas ; relève le recouvrement tous les `every` pas (hors
    /// chronométrage) et vérifie les valeurs à la fin.
    pub fn run(&mut self, steps: usize, every: usize) -> Result<Report, String> {
        let start_energy = self.rigid.energy();
        let mut times = Vec::with_capacity(steps);
        let mut heat = 0.0;
        let mut overlap = 0.0_f64;
        for step in 0..steps {
            let start = Instant::now();
            heat += self
                .advance()
                .map_err(|error| format!("pas {step} : {error}"))?;
            times.push(start.elapsed().as_secs_f64());
            if (step + 1) % every == 0 {
                overlap = overlap.max(self.rigid.overlap());
            }
        }
        let simulation = &self.rigid.simulation;
        let (mut lowest, mut fastest, mut bodies, mut asleep) = (f64::INFINITY, 0.0_f64, 0, 0);
        for id in simulation.bodies() {
            let body = simulation.body(id).ok_or("corps disparu")?;
            let (at, speed) = (body.position().0, body.velocity().0);
            if !(at.is_finite() && speed.is_finite()) {
                return Err(format!("corps {id:?} : position {at}, vitesse {speed}"));
            }
            lowest = lowest.min(at.z);
            fastest = fastest.max(speed.length());
            bodies += 1;
            asleep += usize::from(simulation.is_asleep(id));
        }
        let (mut coldest, mut hottest, mut deflection, mut expansion) =
            (f64::INFINITY, 0.0_f64, 0.0_f64, 0.0_f64);
        for bar in &self.bars {
            if !bar.state.positions.iter().all(|p| p.is_finite()) {
                return Err("barre : position infinie".into());
            }
            for &t in &bar.temperatures {
                coldest = coldest.min(t);
                hottest = hottest.max(t);
            }
            deflection = deflection.max(bar.deflection());
            let mean = bar.temperatures.iter().sum::<f64>() / bar.temperatures.len() as f64;
            expansion = expansion.max(BAR.x * 1.2e-5 * (mean - AIR));
        }
        times.sort_by(f64::total_cmp);
        Ok(Report {
            bodies,
            bars: self.bars.len(),
            steps,
            median: 1e3 * times[steps / 2],
            worst: 1e3 * times[steps - 1],
            total: times.iter().sum(),
            heat,
            unconverged: simulation.contact_report().unconverged_steps,
            asleep,
            lowest,
            fastest,
            energy: (start_energy, self.rigid.energy()),
            overlap,
            coldest,
            hottest,
            deflection,
            expansion,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Construit, avance et juge la scène de charge à `count` corps.
    fn check(count: usize, steps: usize, every: usize) {
        let build = Instant::now();
        let mut load = Load::new(&Compute::new(), count, SEED);
        let built = build.elapsed().as_secs_f64();
        let report = load.run(steps, every).unwrap();
        println!("construction {built:.1} s ; {report:#?}");
        let (before, after) = report.energy;
        // Aucun corps sous le sol au-delà du rayon d'une boule ou d'un cube.
        assert!(report.lowest > 0.0, "corps à z = {} m", report.lowest);
        // Le sol et les contacts dissipent : l'énergie ne croît pas (les barres
        // rendent ce qu'elles ont stocké, au plus).
        assert!(
            after <= before + 1e-6 * before.abs(),
            "énergie {before} J → {after} J"
        );
        assert!(report.overlap <= 1e-3, "recouvrement {} m", report.overlap);
        // Sous l'air : l'élément qui relie le pied chaud au premier sommet froid
        // se dilate selon sa température moyenne, et son refroidissement par
        // dilatation (`c_p − c_v`) va aussi à ce sommet. Artefact de maillage,
        // mesuré le 23 décembre 2026 au pire : −2,3 K à 20 éléments sur la
        // longueur, −1,7 K à 40, −0,13 K à 80.
        assert!(
            report.coldest >= AIR - 3.0 && report.hottest <= HEATED + 1.0,
            "températures de {} à {} K",
            report.coldest,
            report.hottest
        );
        assert!(
            report.hottest > AIR + 10.0,
            "le pied ne chauffe pas la barre"
        );
        assert!(
            report.deflection > 1e-4 && report.deflection < 0.3,
            "flèche {} m",
            report.deflection
        );
    }

    #[test]
    #[ignore = "charge : 10 000 corps, 240 pas, à lancer en --release"]
    fn load_10k() {
        check(10_000, 240, 1);
    }

    #[test]
    #[ignore = "charge : 100 000 corps, 240 pas, à lancer en --release"]
    fn load_100k() {
        check(100_000, 240, 10);
    }

    #[test]
    #[ignore = "charge : 1 000 000 de corps, 240 pas, une heure ou plus en --release"]
    fn load_1m() {
        check(1_000_000, 240, 60);
    }
}
