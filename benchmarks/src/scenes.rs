//! Scénarios mesurés. Chacun est déterministe : mêmes bits à chaque lancement.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, Compute, Cuboid, DQuat, DVec3, EARTH_GRAVITY, EulerRot, Integrator, Particle,
    Plane, Shape, Simulation, shape_gap,
};
use physics_coupling::Coupling;
use physics_deformable::{Material as Rubber, Obstacle, Scheme, Solid, State, TetMesh};
use physics_dynamics::UniformGravity;
use physics_structures::{Fixing, Material, Placed, Structures};

#[cfg(test)]
mod load;

/// Pas de temps des scènes rigides (s).
const STEP: f64 = 1.0 / 120.0;
const FRICTION: f64 = 0.5;
/// Effort du cran « interactif » du bac à sable.
const INTERACTIVE: usize = 150;
/// Graine par défaut des scénarios tirés au hasard (`tas-*`).
pub const SEED: u64 = 7;

/// Nom, description et nombre de pas mesurés de chaque scénario.
pub const SCENARIOS: [(&str, &str, usize); 13] = [
    ("tours-1x10", "1 tour de 10 cubes", 120),
    ("tours-5x10", "5 tours de 10 cubes", 30),
    ("tours-10x10", "10 tours de 10 cubes", 20),
    ("tas-60", "60 cubes versés, contacts interactifs", 120),
    ("tas-125", "125 cubes versés, contacts interactifs", 40),
    ("cubes-1000", "1000 cubes isolés au sol", 60),
    ("toupie-200", "les mêmes et une toupie à 200 rad/s", 60),
    (
        "sommeil-1000",
        "1000 cubes isolés qui s'endorment ensemble",
        75,
    ),
    (
        "sommeil-4000",
        "4000 cubes qui s'endorment, puis dorment près d'un corps qui tombe",
        120,
    ),
    ("mur-200", "mur collé immobile de 200 pièces", 20),
    (
        "mou-192",
        "cube sur mousse de 192 tétraèdres, trapèzes",
        240,
    ),
    ("ef-24576", "24576 tétraèdres, dynamique", 8),
    (
        "ef-statique",
        "41472 tétraèdres, statique (un seul calcul)",
        1,
    ),
];

/// État mesuré à la fin d'un scénario, pour juger que le résultat n'a pas changé.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outcome {
    /// Condensé des bits de l'état final : identique si et seulement si (à une
    /// collision près) le calcul est le même au bit près.
    pub fingerprint: u64,
    /// Pas dont les contacts n'ont pas convergé.
    pub unconverged: u64,
    /// Énergie mécanique finale moins initiale (J) ; `None` sans corps rigide.
    pub energy: Option<f64>,
    /// Plus grand recouvrement final entre deux corps (m).
    pub overlap: Option<f64>,
    /// Plus grand recouvrement entre deux corps à la fin d'un pas, sur tout le
    /// scénario (m).
    pub worst_overlap: Option<f64>,
    /// Plus grande hausse de l'énergie mécanique des corps rigides en un pas (J).
    /// Sans source d'énergie, elle juge la passivité des contacts pas à pas ; avec
    /// un solide déformable, ce qu'il rend aux corps y entre aussi.
    pub worst_gain: Option<f64>,
    /// Plus grand écart horizontal d'un corps à sa position de départ (m).
    pub drift: Option<f64>,
}

/// Une scène prête à avancer.
pub enum Scene {
    Rigid(Rigid),
    Wall(Rigid, Box<Structures>),
    Soft(Rigid, Box<Coupling>),
    Elastic(Box<Elastic>),
}

/// Simulation rigide et ce qu'il faut pour la juger.
pub struct Rigid {
    simulation: Simulation,
    start: Vec<(BodyId, DVec3)>,
    energy: f64,
    /// Énergie à la fin du dernier pas observé.
    last: f64,
    worst_overlap: f64,
    worst_gain: f64,
}

/// Solide déformable seul.
pub struct Elastic {
    solid: Solid,
    state: State,
    loads: Vec<DVec3>,
    fixed: Vec<(usize, [bool; 3])>,
    statics: bool,
}

/// Mélange de bits (rotation, ou exclusif, produit) : empreinte, pas cryptographie.
fn digest(values: impl Iterator<Item = f64>) -> u64 {
    values.fold(0, |hash: u64, value| {
        (hash.rotate_left(5) ^ value.to_bits()).wrapping_mul(0x517c_c1b7_2722_0a95)
    })
}

/// Générateur congruentiel déterministe, dans `[0, 1)`.
fn uniform(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (*seed >> 11) as f64 / (1_u64 << 53) as f64
}

/// Sol plan et pesanteur, sans corps mobile.
fn ground(compute: &Compute) -> Simulation {
    let first = Particle::new(Position(DVec3::ZERO), Velocity(DVec3::ZERO), Mass(1.0)).unwrap();
    let mut simulation = Simulation::new(first, Vec::new(), Time(STEP)).unwrap();
    let placeholder = simulation.bodies().next().unwrap();
    simulation.remove_body(placeholder);
    simulation.set_compute(compute.clone());
    let field = UniformGravity::new(Acceleration(DVec3::Z * -EARTH_GRAVITY)).unwrap();
    simulation.add_field(Box::new(field)).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), plane(DVec3::Z))
        .unwrap();
    simulation
}

fn plane(normal: DVec3) -> Collider {
    Collider::new(Arc::new(Plane::new(normal).unwrap()), 0.0)
        .and_then(|c| c.with_friction(FRICTION))
        .unwrap()
}

fn cube(half: f64) -> Collider {
    Collider::new(Arc::new(Cuboid::new(DVec3::splat(half)).unwrap()), 0.0)
        .and_then(|c| c.with_friction(FRICTION))
        .unwrap()
}

fn add(simulation: &mut Simulation, collider: &Collider, at: DVec3, mass: f64) -> BodyId {
    let body = Particle::new(Position(at), Velocity(DVec3::ZERO), Mass(mass)).unwrap();
    let id = simulation.add_body(body, Vec::new()).unwrap();
    simulation.set_collider(id, collider.clone()).unwrap();
    id
}

impl Rigid {
    fn new(simulation: Simulation) -> Self {
        let mut rigid = Self {
            simulation,
            start: Vec::new(),
            energy: 0.0,
            last: 0.0,
            worst_overlap: 0.0,
            worst_gain: f64::NEG_INFINITY,
        };
        rigid.start = rigid.places();
        rigid.energy = rigid.energy();
        rigid.last = rigid.energy;
        rigid.worst_overlap = rigid.overlap();
        rigid
    }

    /// Après chaque pas, hors chronométrage : recouvrement et hausse d'énergie.
    fn observe(&mut self) {
        self.worst_overlap = self.worst_overlap.max(self.overlap());
        let energy = self.energy();
        self.worst_gain = self.worst_gain.max(energy - self.last);
        self.last = energy;
    }

    fn places(&self) -> Vec<(BodyId, DVec3)> {
        self.simulation
            .bodies()
            .filter_map(|id| Some((id, self.simulation.body(id)?.position().0)))
            .collect()
    }

    /// Cinétique de translation et de rotation, plus pesanteur (J).
    fn energy(&self) -> f64 {
        self.simulation
            .bodies()
            .filter_map(|id| {
                let body = self.simulation.body(id)?;
                let (mass, speed) = (body.mass().0, body.velocity().0);
                let mut energy =
                    mass * (0.5 * speed.length_squared() + EARTH_GRAVITY * body.position().0.z);
                if let Some(spin) = self.simulation.rotation(id)
                    && let Some(properties) = self.simulation.shape(id)?.mass_properties()
                {
                    let local = spin.orientation.inverse() * spin.angular_velocity;
                    energy += 0.5 * mass * local.dot(properties.inertia * local);
                }
                Some(energy)
            })
            .sum()
    }

    /// Plus grand recouvrement entre deux corps mobiles.
    fn overlap(&self) -> f64 {
        let placed: Vec<_> = self
            .places()
            .into_iter()
            .filter_map(|(id, at)| {
                let turn = self
                    .simulation
                    .rotation(id)
                    .map_or(DQuat::IDENTITY, |r| r.orientation);
                let shape = self.simulation.shape(id)?;
                let reach = DVec3::new(
                    shape.support(DVec3::X)?.x,
                    shape.support(DVec3::Y)?.y,
                    shape.support(DVec3::Z)?.z,
                )
                .length();
                Some((shape, at, turn, reach))
            })
            .collect();
        // Balayage le long de x : seules les paires assez proches sur cet axe sont
        // examinées (même résultat que toutes les paires, sans leur coût).
        let mut placed = placed;
        placed.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
        let widest = placed.iter().map(|p| p.3).fold(0.0, f64::max);
        let mut worst = 0.0_f64;
        for (i, (a, p, q, r)) in placed.iter().enumerate() {
            for (b, s, t, u) in &placed[i + 1..] {
                if s.x - p.x > r + widest {
                    break;
                }
                if (*p - *s).length() <= r + u
                    && let Some((gap, _)) = shape_gap((a.as_ref(), *p, *q), (b.as_ref(), *s, *t))
                {
                    worst = worst.max(-gap);
                }
            }
        }
        worst
    }

    fn values(&self) -> Vec<f64> {
        self.places()
            .into_iter()
            .flat_map(|(id, at)| {
                let turn = self
                    .simulation
                    .rotation(id)
                    .map_or(DQuat::IDENTITY, |r| r.orientation);
                at.to_array().into_iter().chain(turn.to_array())
            })
            .collect()
    }

    fn outcome(&self, more: impl Iterator<Item = f64>) -> Outcome {
        // Un corps retiré (cassé) n'a plus d'écart ; aucun scénario n'en retire.
        let drift = self
            .start
            .iter()
            .filter_map(|&(id, at)| {
                let moved = self.simulation.body(id)?.position().0 - at;
                Some(moved.truncate().length())
            })
            .fold(0.0, f64::max);
        Outcome {
            fingerprint: digest(self.values().into_iter().chain(more)),
            unconverged: self.simulation.contact_report().unconverged_steps,
            energy: Some(self.energy() - self.energy),
            overlap: Some(self.overlap()),
            worst_overlap: Some(self.worst_overlap),
            worst_gain: Some(self.worst_gain).filter(|gain| gain.is_finite()),
            drift: Some(drift),
        }
    }
}

impl Scene {
    /// Construit le scénario `name` avec la graine par défaut ; `None` si ce nom
    /// n'existe pas.
    #[cfg(test)]
    pub fn build(name: &str, compute: &Compute) -> Option<Self> {
        Self::build_seeded(name, compute, SEED)
    }

    /// Comme [`Self::build`], avec la graine des scénarios tirés au hasard.
    pub fn build_seeded(name: &str, compute: &Compute, seed: u64) -> Option<Self> {
        Some(match name {
            "tours-1x10" => towers(compute, 1, 10),
            "tours-5x10" => towers(compute, 5, 10),
            "tours-10x10" => towers(compute, 10, 10),
            "tas-60" => heap(compute, 60, seed),
            "tas-125" => heap(compute, 125, seed),
            "cubes-1000" => Self::Rigid(Rigid::new(apart(compute, 1000))),
            "toupie-200" => spinner(compute, 1000, 200.0),
            "sommeil-1000" => {
                let mut simulation = apart(compute, 1000);
                simulation.use_sleeping();
                Self::Rigid(Rigid::new(simulation))
            }
            "sommeil-4000" => {
                // Le corps qui tombe, loin des cubes, reste éveillé : après
                // l'endormissement (vers le 60ᵉ pas), le coût des dormeurs.
                let mut simulation = apart(compute, 4000);
                add(
                    &mut simulation,
                    &cube(0.2),
                    DVec3::new(-5.0, -5.0, 50.0),
                    10.0,
                );
                simulation.use_sleeping();
                Self::Rigid(Rigid::new(simulation))
            }
            "mur-200" => wall(compute, 20, 10),
            "mou-192" => foam(compute),
            "ef-24576" => elastic(compute, DVec3::ONE, (16, 16, 16), false),
            "ef-statique" => elastic(compute, DVec3::new(0.2, 0.2, 0.1), (24, 24, 12), true),
            _ => return None,
        })
    }

    /// Fait un pas : seul ce qui est ici est chronométré.
    pub fn advance(&mut self) -> Result<(), String> {
        match self {
            Self::Rigid(rigid) => rigid.simulation.advance().map_err(|e| e.to_string()),
            Self::Wall(rigid, structures) => structures
                .step(&mut rigid.simulation)
                .map(|_| ())
                .map_err(|e| e.to_string()),
            Self::Soft(rigid, coupling) => coupling
                .advance(&mut rigid.simulation)
                .map_err(|e| format!("{e:?}")),
            Self::Elastic(elastic) => elastic.advance(),
        }
    }

    /// À appeler après chaque pas, hors chronométrage.
    pub fn observe(&mut self) {
        match self {
            Self::Rigid(rigid) | Self::Wall(rigid, _) | Self::Soft(rigid, _) => rigid.observe(),
            Self::Elastic(_) => {}
        }
    }

    /// État final.
    pub fn outcome(&self) -> Outcome {
        match self {
            Self::Rigid(rigid) => rigid.outcome(std::iter::empty()),
            // Un mur ancré ne bouge pas : ce sont ses contraintes qu'il faut comparer.
            Self::Wall(rigid, structures) => rigid.outcome(structures.stresses().into_values()),
            Self::Soft(rigid, coupling) => {
                rigid.outcome(coupling.state.positions.iter().flat_map(|p| p.to_array()))
            }
            Self::Elastic(elastic) => Outcome {
                fingerprint: digest(elastic.state.positions.iter().flat_map(|p| p.to_array())),
                unconverged: 0,
                energy: None,
                overlap: None,
                worst_overlap: None,
                worst_gain: None,
                drift: None,
            },
        }
    }
}

impl Elastic {
    fn advance(&mut self) -> Result<(), String> {
        if self.statics {
            self.state.positions = self
                .solid
                .solve_static(&self.loads, &self.fixed)
                .map_err(|e| e.to_string())?;
            return Ok(());
        }
        self.solid
            .step(
                &mut self.state,
                &self.loads,
                &self.fixed,
                1e-3,
                Scheme::BackwardEuler,
            )
            .map_err(|e| e.to_string())
    }
}

/// Tours éloignées les unes des autres : autant d'îlots de contact indépendants.
fn towers(compute: &Compute, count: usize, height: usize) -> Scene {
    let mut simulation = ground(compute);
    let collider = cube(0.2);
    for tower in 0..count {
        for level in 0..height {
            let at = DVec3::new(
                (tower % 10) as f64 * 1.5,
                (tower / 10) as f64 * 1.5,
                0.2 + 0.4 * level as f64,
            );
            add(&mut simulation, &collider, at, 10.0);
        }
    }
    Scene::Rigid(Rigid::new(simulation))
}

/// Cubes lâchés de travers entre quatre murs.
fn heap(compute: &Compute, count: usize, seed: u64) -> Scene {
    const SIDE: usize = 5;
    // Plus que la diagonale d'un cube (`0,2 √3 ≈ 0,346 m`) : quelle que soit leur
    // inclinaison, les cubes ne se recouvrent pas au départ. (À `0,25 m`, ils se
    // recouvraient de `5 cm`, et leur écartement ajoutait de l'énergie.)
    const PITCH: f64 = 0.36;
    let mut simulation = ground(compute);
    simulation.use_interactive_contacts(INTERACTIVE);
    let wall = SIDE as f64 * PITCH * 0.5 + 0.02;
    for inward in [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y] {
        simulation
            .add_static(Position(-inward * wall), plane(inward))
            .unwrap();
    }
    let collider = cube(0.1);
    let mut seed = seed;
    for index in 0..count {
        let (column, row) = (index % SIDE, (index / SIDE) % SIDE);
        let at = DVec3::new(
            (column as f64 - 2.0) * PITCH,
            (row as f64 - 2.0) * PITCH,
            0.2 + PITCH * (index / (SIDE * SIDE)) as f64,
        );
        let id = add(&mut simulation, &collider, at, 8.0);
        let angles = [(); 3].map(|()| uniform(&mut seed) - 0.5);
        let tilt = DQuat::from_euler(EulerRot::XYZ, angles[0], angles[1], angles[2]);
        simulation.set_rotation(id, tilt, DVec3::ZERO).unwrap();
    }
    Scene::Rigid(Rigid::new(simulation))
}

/// Cubes posés à un mètre les uns des autres.
fn apart(compute: &Compute, count: usize) -> Simulation {
    let mut simulation = ground(compute);
    let collider = cube(0.2);
    let side = (count as f64).sqrt().ceil() as usize;
    for index in 0..count {
        let at = DVec3::new((index % side) as f64, (index / side) as f64, 0.2);
        add(&mut simulation, &collider, at, 10.0);
    }
    simulation
}

/// Un corps rapide, loin de tout, parmi des cubes au repos.
fn spinner(compute: &Compute, count: usize, speed: f64) -> Scene {
    let mut simulation = apart(compute, count);
    let id = add(
        &mut simulation,
        &cube(0.2),
        DVec3::new(-5.0, -5.0, 50.0),
        10.0,
    );
    simulation
        .set_rotation(id, DQuat::IDENTITY, DVec3::Z * speed)
        .unwrap();
    Scene::Rigid(Rigid::new(simulation))
}

/// Mur de briques de béton collées, ancré au sol.
fn wall(compute: &Compute, columns: usize, rows: usize) -> Scene {
    let mut simulation = ground(compute);
    let mut structures = Structures::new(DVec3::Z * -EARTH_GRAVITY, 0.0, FRICTION);
    let material = Material::named("BETON").expect("béton au catalogue");
    let half = DVec3::new(0.1, 0.05, 0.05);
    for row in 0..rows {
        for column in 0..columns {
            let stagger = if row % 2 == 0 { 0.0 } else { half.x };
            let position = DVec3::new(
                column as f64 * 2.0 * half.x + stagger,
                0.0,
                half.z * (1 + 2 * row) as f64,
            );
            let shape: Arc<dyn Shape> = Arc::new(Cuboid::new(half).unwrap());
            let touches =
                structures.touching(&simulation, shape.as_ref(), position, DQuat::IDENTITY);
            let mut vertices = shape.feature(DVec3::X);
            vertices.extend(shape.feature(-DVec3::X));
            let mass = material.density * shape.volume().unwrap();
            let fixing = if row == 0 {
                Fixing::Anchor
            } else {
                Fixing::Mortar
            };
            let piece = Placed {
                shape,
                position,
                orientation: DQuat::IDENTITY,
                velocity: DVec3::ZERO,
                material,
                mass,
                vertices,
            };
            structures
                .add(&mut simulation, piece, &touches, fixing)
                .unwrap();
        }
    }
    Scene::Wall(Rigid::new(simulation), Box::new(structures))
}

/// Montage de la scène `mou` du bac à sable : un cube posé sur un bloc de mousse.
fn foam(compute: &Compute) -> Scene {
    let block = TetMesh::block(DVec3::new(1.0, 1.0, 0.3), (4, 4, 2)).unwrap();
    let centred = block
        .rest()
        .iter()
        .map(|p| *p - DVec3::new(0.5, 0.5, 0.0))
        .collect();
    let mesh = TetMesh::new(centred, block.tets().to_vec()).unwrap();
    let solid = Solid::new(mesh, Rubber::new(1.5e4, 0.35, 300.0).unwrap())
        .with_compute(compute.clone())
        .with_damping(0.0, 2e-3)
        .and_then(|s| s.with_tolerance(1e-9, 1e-18))
        .unwrap();
    let state = solid.rest_state();
    let weight = DVec3::Z * -EARTH_GRAVITY;

    let mut simulation = ground(compute).with_integrator(Integrator::SemiImplicitEuler);
    let mass = 30.0;
    let id = add(
        &mut simulation,
        &cube(0.3),
        DVec3::new(0.03, 0.02, 0.75),
        mass,
    );

    let mut coupling = Coupling::new(solid, state, STEP);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| weight * *m)
        .collect();
    coupling.obstacles = vec![Obstacle::plane(DVec3::ZERO, DVec3::Z).unwrap()];
    coupling.friction = FRICTION;
    coupling.scheme = Scheme::Trapezoidal;
    coupling.carry_weight(true);
    coupling.attach(id, weight * mass);
    Scene::Soft(Rigid::new(simulation), Box::new(coupling))
}

/// Bloc encastré à sa base et chargé vers le bas.
fn elastic(
    compute: &Compute,
    size: DVec3,
    divisions: (usize, usize, usize),
    statics: bool,
) -> Scene {
    let mesh = TetMesh::block(size, divisions).unwrap();
    let solid =
        Solid::new(mesh, Rubber::new(1e6, 0.3, 1000.0).unwrap()).with_compute(compute.clone());
    let state = solid.rest_state();
    let count = state.positions.len();
    let load = if statics { -100.0 / count as f64 } else { -2.0 };
    let fixed = (0..count)
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    Scene::Elastic(Box::new(Elastic {
        solid,
        state,
        loads: vec![DVec3::Z * load; count],
        fixed,
        statics,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_listed_scenario_exists() {
        for (name, _, steps) in SCENARIOS {
            assert!(Scene::build(name, &Compute::serial()).is_some(), "{name}");
            assert!(steps > 0);
        }
        assert!(Scene::build("inconnu", &Compute::serial()).is_none());
    }

    /// Un recouvrement au départ est écarté par le moteur, qui ajoute alors de
    /// l'énergie : `ΔE` ne jugerait plus les contacts.
    #[test]
    fn no_scenario_starts_with_overlapping_bodies() {
        for (name, _, _) in SCENARIOS {
            let rigid = match Scene::build(name, &Compute::serial()).unwrap() {
                Scene::Rigid(rigid) | Scene::Wall(rigid, _) | Scene::Soft(rigid, _) => rigid,
                Scene::Elastic(_) => continue,
            };
            // Les piles se touchent : l'arrondi, pas plus (jeu du moteur : `1e-9`).
            assert!(rigid.overlap() <= 1e-9, "{name} : {}", rigid.overlap());
        }
    }

    /// Tas versé sur plusieurs graines reproductibles : à aucun pas les contacts ne
    /// créent d'énergie au-delà de l'arrondi, ni ne laissent un recouvrement au-delà
    /// du jeu toléré en mode interactif (`1e-6 m` mesuré). Mesuré le
    /// 22 décembre 2026 sur les graines 1 à 8 : hausse au plus `4,3e-5 J` en un pas
    /// (énergie potentielle de départ ≈ `1e3 J`), recouvrement au plus `1,0e-6 m`.
    /// Les pas non convergés ne sont pas jugés (mode interactif, 0 à 5 par graine).
    #[test]
    #[ignore = "long : 8 tas de 120 pas, à lancer en --release"]
    fn heaps_on_several_seeds_create_no_energy_and_keep_apart() {
        for seed in 1..=8 {
            let mut scene = Scene::build_seeded("tas-60", &Compute::new(), seed).unwrap();
            for _ in 0..120 {
                scene.advance().unwrap();
                scene.observe();
            }
            let outcome = scene.outcome();
            let gain = outcome.worst_gain.unwrap();
            let overlap = outcome.worst_overlap.unwrap();
            assert!(gain <= 1e-3, "graine {seed} : {gain} J gagnés en un pas");
            assert!(overlap <= 2e-6, "graine {seed} : recouvrement {overlap} m");
        }
    }

    /// Séparation économe (`use_economical_separation`, mode éco d'Optimix)
    /// comparée au calcul sans elle. Mesuré le 23 décembre 2026 :
    /// - piles et tours : positions identiques au bit près (la séparation y
    ///   converge avant de stagner) ;
    /// - tas de 125 cubes, graines 1 à 8 : aucune énergie créée, recouvrement au
    ///   plus `1,0e-6 m` comme sans l'option, hauteur moyenne du tas à `5,1 mm`
    ///   près. Depuis le 25 décembre 2026, un groupe remis à sa pose de départ faute
    ///   de pouvoir payer sa séparation peut laisser `6,3e-6 m` à un voisin, sur un
    ///   pas (graine 7). Chaque cube peut finir ailleurs (jusqu'à `34 cm`) : le tas est
    ///   chaotique, une tolérance changée de `0,01 %` en déplace déjà un de `15 cm`.
    #[test]
    #[ignore = "long : 16 tas de 120 pas, à lancer en --release"]
    fn economical_separation_keeps_heaps_apart_and_at_the_same_height() {
        let run = |name: &str, seed: u64, economical: bool| {
            let mut scene = Scene::build_seeded(name, &Compute::new(), seed).unwrap();
            if economical && let Scene::Rigid(rigid) = &mut scene {
                rigid.simulation.use_economical_separation();
            }
            for _ in 0..120 {
                scene.advance().unwrap();
                scene.observe();
            }
            let Scene::Rigid(rigid) = &scene else {
                unreachable!("{name} est un scénario de corps rigides")
            };
            (rigid.places(), scene.outcome())
        };
        let height = |places: &[(BodyId, DVec3)]| {
            places.iter().map(|(_, at)| at.z).sum::<f64>() / places.len() as f64
        };
        let (exact, _) = run("tours-5x10", 1, false);
        let (economical, _) = run("tours-5x10", 1, true);
        assert_eq!(exact, economical);
        for seed in 1..=8 {
            let (exact, _) = run("tas-125", seed, false);
            let (economical, outcome) = run("tas-125", seed, true);
            let gain = outcome.worst_gain.unwrap();
            let overlap = outcome.worst_overlap.unwrap();
            assert!(gain <= 1e-3, "graine {seed} : {gain} J gagnés en un pas");
            assert!(overlap <= 1e-5, "graine {seed} : recouvrement {overlap} m");
            let drop = height(&economical) - height(&exact);
            assert!(
                drop.abs() <= 1e-2,
                "graine {seed} : hauteur moyenne {drop} m"
            );
        }
    }

    /// L'empreinte ne vaut comme preuve de non-régression que si un même calcul la
    /// redonne, quel que soit le nombre de fils.
    #[test]
    fn a_scenario_gives_the_same_outcome_whatever_the_threads() {
        let run = |compute: &Compute| {
            let mut scene = Scene::build("tas-60", compute).unwrap();
            for _ in 0..5 {
                scene.advance().unwrap();
            }
            scene.outcome()
        };
        let serial = run(&Compute::serial());
        assert_eq!(serial, run(&Compute::with_threads(4).unwrap()));
        assert!(serial.energy.unwrap() <= 0.0);
    }
}
