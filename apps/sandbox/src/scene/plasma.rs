//! Les scènes `fusion` (un tokamak à zéro dimension) et `plasma` (des plasmas
//! courants et leurs grandeurs). Le calcul est dans `physics-plasma` ; les boules
//! dessinées illustrent, elles ne sont pas des particules simulées une à une.
//! Voir `.agents/knowledge/physics/plasma/plasmas-and-fusion.md`.

use engine_core::{DQuat, DVec3};
use physics_plasma::{
    Beams, CHARGE, Disruption, ELECTRON_MASS, Element, KELVIN_PER_EV, PROTON_MASS, Reaction,
    Tokamak, TokamakState, bremsstrahlung, coulomb_logarithm, debye_length, gyrofrequency,
    gyroradius, ionization, particles_in_debye_sphere, paschen_air, plasma_frequency,
    spitzer_resistivity,
};
use physics_radioactivity::{Matter, air_kerma_rate};

use super::nuclear::{DOSE_FAST, removal};
use super::{Drawn, Mesh, Scene, TIME_STEP, Visual};

/// Pas de jeu entre deux avances du tokamak, et temps de plasma par avance, s.
const PERIOD: u32 = 6;
const ADVANCE: f64 = 0.1;
/// Béton entre le plasma et le joueur, m.
const SHIELD: f64 = 3.0;
/// Température de départ, keV.
const START: f64 = 1.0;
const CENTER: DVec3 = DVec3::new(0.0, 0.0, 0.7);

fn ball(position: DVec3, scale: f64, color: [f32; 3]) -> Drawn {
    Drawn {
        position,
        orientation: DQuat::IDENTITY,
        visual: Visual {
            mesh: Mesh::Sphere,
            scale: DVec3::splat(scale),
            color,
            opacity: 1.0,
            material: None,
        },
    }
}

/// `valeur unité` avec le préfixe qui convient.
fn scaled(value: f64, unit: &str) -> String {
    let steps = [
        (1e12, "T"),
        (1e9, "G"),
        (1e6, "M"),
        (1e3, "K"),
        (1.0, ""),
        (1e-3, "M"),
        (1e-6, "U"),
        (1e-9, "N"),
    ];
    let (size, prefix) = steps
        .into_iter()
        .find(|(size, _)| value.abs() >= *size)
        .unwrap_or((1e-12, "P"));
    // La police n'a que des majuscules : « méga » et « milli » s'écrivent en entier.
    let prefix = match (size < 1.0, prefix) {
        (true, "M") => "MILLI-",
        (false, "M") => "MEGA-",
        _ => prefix,
    };
    format!("{:.2} {prefix}{unit}", value / size)
}

/// Une machine proposée.
struct Preset {
    name: &'static str,
    fuel: Reaction,
    heating: f64,
    field: f64,
}

const PRESETS: [Preset; 5] = [
    Preset {
        name: "ITER, DEUTERIUM-TRITIUM, 50 MW",
        fuel: Reaction::DeuteriumTritium,
        heating: 50e6,
        field: 5.3,
    },
    Preset {
        name: "ITER, DEUTERIUM-TRITIUM, 200 MW",
        fuel: Reaction::DeuteriumTritium,
        heating: 200e6,
        field: 5.3,
    },
    Preset {
        name: "DEUTERIUM SEUL, 50 MW",
        fuel: Reaction::DeuteriumNeutron,
        heating: 50e6,
        field: 5.3,
    },
    Preset {
        name: "DEUTERIUM-HELIUM 3, 100 MW",
        fuel: Reaction::DeuteriumHelium,
        heating: 100e6,
        field: 5.3,
    },
    Preset {
        name: "CHAMP FAIBLE (2 T), 200 MW",
        fuel: Reaction::DeuteriumTritium,
        heating: 200e6,
        field: 2.0,
    },
];

pub(super) struct FusionBench {
    preset: usize,
    /// Densité en `10¹⁹ m⁻³`.
    density: i32,
    state: Option<TokamakState>,
    temperature: f64,
    /// Secondes de plasma depuis l'allumage ; négatif : éteint, en attente.
    time: f64,
    last: Option<Disruption>,
    count: u32,
}

impl FusionBench {
    pub fn new() -> Self {
        Self {
            preset: 0,
            density: 10,
            state: None,
            temperature: START,
            time: 0.0,
            last: None,
            count: 0,
        }
    }

    fn machine(&self) -> Tokamak {
        let preset = &PRESETS[self.preset];
        Tokamak {
            density: f64::from(self.density) * 1e19,
            heating: preset.heating,
            fuel: preset.fuel,
            field: preset.field,
            ..Tokamak::ITER
        }
    }

    pub fn adjust(&mut self, next: i32, denser: i32) {
        self.density = (self.density + denser).clamp(1, 20);
        if next != 0 {
            self.preset = (self.preset as i32 + next).rem_euclid(PRESETS.len() as i32) as usize;
            self.temperature = START;
            self.time = 0.0;
            self.last = None;
            self.state = None;
        }
    }

    pub fn step(&mut self) {
        if self.count.is_multiple_of(PERIOD) {
            if self.time < 0.0 {
                // Trois secondes avant de rallumer.
                self.time += f64::from(PERIOD) * TIME_STEP;
                if self.time >= 0.0 {
                    self.time = 0.0;
                    self.temperature = START;
                }
            } else {
                let state = self.machine().advance(self.temperature, ADVANCE);
                self.temperature = state.temperature;
                self.time += ADVANCE;
                if let Some(why) = state.disruption {
                    self.last = Some(why);
                    self.time = -3.0;
                }
                self.state = Some(state);
            }
        }
        self.count += 1;
    }

    /// Neutrons de 14 MeV par seconde (ceux de D-D en font moins, à 2,45 MeV).
    fn neutrons(&self) -> f64 {
        let energy = match PRESETS[self.preset].fuel {
            Reaction::DeuteriumTritium => 14.07,
            _ => 2.45,
        };
        (self.state.filter(|_| self.time >= 0.0))
            .map_or(0.0, |s| s.neutrons / (energy * 1e6 * CHARGE))
    }

    pub fn lines(&self) -> Vec<String> {
        let machine = self.machine();
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", PRESETS[self.preset].name),
            format!(
                "DENSITE: {}E19 PAR M3, LIMITE {:.0}E19   (FLECHES HAUT ET BAS)",
                self.density,
                machine.greenwald_density() / 1e19
            ),
        ];
        if let Some(state) = self.state {
            lines.push(format!(
                "TEMPERATURE: {:.1} KEV, SOIT {:.0} MILLIONS DE K",
                state.temperature,
                state.temperature * 1e3 * KELVIN_PER_EV / 1e6
            ));
            lines.push(format!(
                "FUSION: {}   DONT NEUTRONS: {}",
                scaled(state.fusion, "W"),
                scaled(state.neutrons, "W")
            ));
            lines.push(format!(
                "GAIN Q: {:.2}   FREINAGE: {}   CONFINEMENT: {:.2} S",
                state.fusion / machine.heating,
                scaled(state.radiation, "W"),
                state.confinement
            ));
        }
        if let Some(why) = self.last.filter(|_| self.time < 0.0) {
            let why = match why {
                Disruption::Density => "DENSITE",
                Disruption::Pressure => "PRESSION",
            };
            lines.push(format!("DISJONCTION : LIMITE DE {why} DEPASSEE"));
        }
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        const AROUND: usize = 64;
        const RING: usize = 10;
        let mut all = Vec::new();
        // Les bobines du champ toroïdal.
        for i in 0..12 {
            let around = f64::from(i) / 12.0 * std::f64::consts::TAU;
            let out = DVec3::new(around.cos(), around.sin(), 0.0);
            for j in 0..28 {
                let turn = f64::from(j) / 28.0 * std::f64::consts::TAU;
                let at = out * (0.62 + 0.27 * turn.cos()) + DVec3::Z * 0.42 * turn.sin();
                all.push(ball(CENTER + at, 0.045, [0.72, 0.45, 0.2]));
            }
        }
        if self.time < 0.0 {
            return all;
        }
        // La couleur suit la température.
        let hot = (self.temperature / 20.0).clamp(0.0, 1.0).sqrt() as f32;
        let color = [1.0 - 0.3 * hot, 0.2 + 0.6 * hot, 0.25 + 0.75 * hot];
        let drift = f64::from(self.count) * TIME_STEP * (1.0 + self.temperature / 5.0);
        for i in 0..AROUND {
            for j in 0..RING {
                // Les lignes de champ s'enroulent autour du tore.
                let around = i as f64 / AROUND as f64 * std::f64::consts::TAU + 0.3 * drift;
                let turn = j as f64 / RING as f64 * std::f64::consts::TAU + 2.0 * around + drift;
                let radius = if j % 2 == 0 { 0.13 } else { 0.07 };
                let out = DVec3::new(around.cos(), around.sin(), 0.0);
                let at = out * (0.62 + radius * turn.cos()) + DVec3::Z * 1.6 * radius * turn.sin();
                all.push(ball(CENTER + at, 0.028, color));
            }
        }
        all
    }

    #[cfg(test)]
    pub fn state(&self) -> Option<TokamakState> {
        self.state
    }
}

/// Un plasma courant : ordres de grandeur usuels.
struct Gas {
    name: &'static str,
    element: Element,
    /// Atomes (neutres et ions) par m³.
    atoms: f64,
    /// Température des électrons, eV.
    temperature: f64,
    /// Électrons par m³ quand le gaz est hors équilibre (la loi de Saha ne vaut
    /// pas) ou presque vide.
    electrons: Option<f64>,
    /// Champ magnétique, T.
    field: f64,
    color: [f32; 3],
}

const GASES: [Gas; 8] = [
    Gas {
        name: "FLAMME AVEC DU SODIUM",
        element: Element::SODIUM,
        atoms: 1e18,
        temperature: 0.19,
        electrons: None,
        field: 5e-5,
        color: [1.0, 0.65, 0.1],
    },
    Gas {
        name: "TUBE AU NEON (ELECTRONS CHAUDS, GAZ FROID)",
        element: Element::NEON,
        atoms: 2.5e23,
        temperature: 2.0,
        electrons: Some(1e16),
        field: 5e-5,
        color: [1.0, 0.25, 0.15],
    },
    Gas {
        name: "ARC DE SOUDURE (ARGON)",
        element: Element::ARGON,
        atoms: 5e23,
        temperature: 1.1,
        electrons: None,
        field: 0.02,
        color: [0.6, 0.65, 1.0],
    },
    Gas {
        name: "ECLAIR (AIR)",
        element: Element::NITROGEN,
        atoms: 5e24,
        temperature: 2.6,
        electrons: None,
        field: 0.1,
        color: [0.75, 0.6, 1.0],
    },
    Gas {
        name: "SURFACE DU SOLEIL",
        element: Element::HYDROGEN,
        atoms: 1e23,
        temperature: 0.5,
        electrons: None,
        field: 1e-4,
        color: [1.0, 0.85, 0.5],
    },
    Gas {
        name: "COURONNE SOLAIRE",
        element: Element::HYDROGEN,
        atoms: 1e15,
        temperature: 100.0,
        electrons: Some(1e15),
        field: 1e-3,
        color: [0.8, 0.9, 1.0],
    },
    Gas {
        name: "NEBULEUSE INTERSTELLAIRE",
        element: Element::HYDROGEN,
        atoms: 1e8,
        temperature: 0.7,
        electrons: Some(1e8),
        field: 5e-10,
        color: [0.9, 0.3, 0.5],
    },
    Gas {
        name: "COEUR D UN TOKAMAK",
        element: Element::HYDROGEN,
        atoms: 1e20,
        temperature: 1e4,
        electrons: Some(1e20),
        field: 5.3,
        color: [0.7, 0.8, 1.0],
    },
];

pub(super) struct PlasmaBench {
    gas: usize,
    /// Température en quarts d'octave autour de celle du plasma choisi.
    warmth: i32,
    count: u32,
}

impl PlasmaBench {
    pub fn new() -> Self {
        Self {
            gas: 0,
            warmth: 0,
            count: 0,
        }
    }

    pub fn adjust(&mut self, next: i32, warmer: i32) {
        self.warmth = (self.warmth + warmer).clamp(-12, 24);
        if next != 0 {
            self.gas = (self.gas as i32 + next).rem_euclid(GASES.len() as i32) as usize;
            self.warmth = 0;
        }
    }

    pub fn step(&mut self) {
        self.count += 1;
    }

    /// Température (eV), électrons par m³ et part des atomes ionisés.
    fn state(&self) -> (f64, f64, f64) {
        let gas = &GASES[self.gas];
        let temperature = gas.temperature * (f64::from(self.warmth) / 4.0).exp2();
        match gas.electrons {
            Some(electrons) => (temperature, electrons, (electrons / gas.atoms).min(1.0)),
            None => {
                let found = ionization(gas.element, gas.atoms, temperature);
                (temperature, found.electrons, 1.0 - found.shares[0])
            }
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let gas = &GASES[self.gas];
        let (t, n, share) = self.state();
        let mass = PROTON_MASS;
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", gas.name),
            format!(
                "TEMPERATURE: {:.2e} K ({t:.2} EV)   (FLECHES HAUT ET BAS)",
                t * KELVIN_PER_EV
            ),
            format!(
                "ELECTRONS: {n:.2e} PAR M3   ATOMES IONISES: {:.3} %",
                100.0 * share
            ),
            format!(
                "LONGUEUR DE DEBYE: {}   FREQUENCE DE PLASMA: {}",
                scaled(debye_length(n, t), "M"),
                scaled(plasma_frequency(n), "HZ")
            ),
            format!(
                "PARTICULES DANS LA SPHERE DE DEBYE: {:.1e}   LN LAMBDA: {:.1}",
                particles_in_debye_sphere(n, t),
                coulomb_logarithm(n, t, 1.0)
            ),
            format!(
                "CHAMP {:.1e} T : ELECTRONS A {}",
                gas.field,
                scaled(
                    gyrofrequency(CHARGE, ELECTRON_MASS, gas.field) / std::f64::consts::TAU,
                    "HZ"
                )
            ),
            format!(
                "RAYON DE GIRATION: ELECTRONS {}, PROTONS {}",
                scaled(gyroradius(ELECTRON_MASS, t, gas.field), "M"),
                scaled(gyroradius(mass, t, gas.field), "M")
            ),
            format!(
                "RESISTIVITE: {:.1e} OHM M   FREINAGE: {} PAR M3",
                spitzer_resistivity(n, t, 1.0),
                scaled(bremsstrahlung(n, t, n), "W")
            ),
        ];
        // Les décharges : ce qu'il faut pour les allumer dans l'air.
        if (1..=3).contains(&self.gas)
            && let Some(voltage) = paschen_air(101_325.0, 0.01)
        {
            lines.push(format!(
                "POUR ALLUMER UN ARC DE 1 CM DANS L AIR: {}",
                scaled(voltage, "V")
            ));
        }
        lines.into_iter().map(|l| l.to_uppercase()).collect()
    }

    /// Des ions (gros) et des électrons (petits) qui tournent autour du champ,
    /// vertical ; les neutres sont gris et immobiles. Les rayons et les vitesses
    /// sont agrandis ou ralentis pour se voir.
    pub fn drawn(&self) -> Vec<Drawn> {
        const PAIRS: usize = 90;
        let gas = &GASES[self.gas];
        let (t, _, share) = self.state();
        let ionized = (share * PAIRS as f64).ceil() as usize;
        let time = f64::from(self.count) * TIME_STEP;
        let speed = (t / gas.temperature).sqrt();
        // Points répartis par le nombre d'or.
        let spread = |i: usize, k: f64| (i as f64 * k).fract();
        let mut all = Vec::new();
        for i in 0..PAIRS {
            let base = CENTER
                + DVec3::new(
                    1.2 * (spread(i, 0.618_034) - 0.5),
                    1.2 * (spread(i, 0.754_878) - 0.5),
                    0.9 * (spread(i, 0.569_84) - 0.5),
                );
            if i >= ionized {
                all.push(ball(base, 0.04, [0.45, 0.45, 0.48]));
                continue;
            }
            let phase = i as f64 * 2.4;
            let circle =
                |radius: f64, angle: f64| radius * DVec3::new(angle.cos(), angle.sin(), 0.0);
            let ion = base + circle(0.07, phase + 2.0 * speed * time);
            let electron = base + circle(0.035, -phase - 9.0 * speed * time);
            all.push(ball(ion, 0.04, gas.color));
            all.push(ball(electron, 0.016, [0.3, 0.6, 1.0]));
        }
        all
    }
}

impl Scene {
    /// Les plasmas des scènes `fusion` et `plasma`, et la dose du premier.
    pub(super) fn run_plasmas(&mut self) {
        if let Some(plasma) = &mut self.plasma {
            plasma.step();
        }
        let eye = self.target;
        let Some(fusion) = &mut self.fusion else {
            return;
        };
        fusion.step();
        let neutrons = fusion.neutrons();
        if neutrons <= 0.0 {
            return;
        }
        let distance = CENTER.distance(eye).max(1.0);
        let wall = [physics_radioactivity::Layer {
            matter: Matter::Concrete,
            density: 2300.0,
            thickness: SHIELD,
        }];
        let flux = neutrons * (-removal(Matter::Concrete, 2300.0) * SHIELD).exp()
            / (4.0 * std::f64::consts::PI * distance * distance);
        // Environ un photon de 4 MeV par neutron capturé autour.
        let gamma = neutrons * air_kerma_rate(&[(4000.0, 1.0)], distance, &wall);
        let rate = flux * DOSE_FAST + gamma;
        self.radiation.expose(rate * TIME_STEP, rate);
    }
}

/// Essais de la scène `instabilite` : nom, vitesse des faisceaux, écart de départ.
const TRIALS: [(&str, f64, f64); 3] = [
    ("DEUX FAISCEAUX CROISES : ILS S ENROULENT", 1.0, 1e-3),
    ("PLASMA FROID ECARTE : IL OSCILLE", 0.0, 0.05),
    ("FAISCEAUX TROP RAPIDES : RIEN NE CROIT", 2.0, 1e-3),
];
/// Électrons suivis, mailles, et électrons dessinés.
const ELECTRONS: usize = 4000;
const CELLS: usize = 64;
const DRAWN: usize = 800;
/// Temps de plasma (`1/ω_p`) par seconde de jeu.
const SPEEDS: [f64; 4] = [1.0, 3.0, 6.0, 12.0];

/// La scène `instabilite` : l'espace des phases d'un plasma à une dimension,
/// position à l'horizontale et vitesse à la verticale.
pub(super) struct Instability {
    trial: usize,
    pace: usize,
    beams: Beams,
    /// Temps écoulé, en `1/ω_p`.
    time: f64,
}

impl Instability {
    pub fn new() -> Self {
        Self::of(0, 1)
    }

    fn of(trial: usize, pace: usize) -> Self {
        let (_, speed, shake) = TRIALS[trial];
        // La longueur qui fait croître le plus vite des faisceaux de vitesse 1.
        let length = std::f64::consts::TAU / 0.375_f64.sqrt();
        Self {
            trial,
            pace,
            beams: Beams::new(ELECTRONS, CELLS, length, speed, shake),
            time: 0.0,
        }
    }

    pub fn adjust(&mut self, next: i32, faster: i32) {
        self.pace = (self.pace as i32 + faster).clamp(0, SPEEDS.len() as i32 - 1) as usize;
        if next != 0 {
            let trial = (self.trial as i32 + next).rem_euclid(TRIALS.len() as i32) as usize;
            *self = Self::of(trial, self.pace);
        }
    }

    pub fn step(&mut self) {
        let dt = SPEEDS[self.pace] * TIME_STEP;
        self.beams.step(dt);
        self.time += dt;
    }

    pub fn lines(&self) -> Vec<String> {
        vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", TRIALS[self.trial].0),
            format!("TEMPS X {}   (FLECHES HAUT ET BAS)", SPEEDS[self.pace]),
            format!("{ELECTRONS} ELECTRONS SIMULES, IONS IMMOBILES"),
            "A L HORIZONTALE LA POSITION, A LA VERTICALE LA VITESSE".into(),
            format!("TEMPS: {:.0} / FREQUENCE PLASMA", self.time),
            format!(
                "ENERGIE DU CHAMP: {:.4}   DES ELECTRONS: {:.4}",
                self.beams.field_energy(),
                self.beams.kinetic_energy()
            ),
        ]
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        const WIDTH: f64 = 2.4;
        const HEIGHT: f64 = 0.35;
        let place =
            |x: f64, z: f64| DVec3::new((x / self.beams.length - 0.5) * WIDTH, 0.0, 1.1 + z);
        let mut all: Vec<Drawn> = (0..DRAWN)
            .map(|k| {
                // Autant d'électrons de chaque faisceau (rangs pairs et impairs).
                let i = 2 * (k / 2 * (ELECTRONS / DRAWN)) + k % 2;
                let color = if self.trial != 1 && i % 2 == 1 {
                    [1.0, 0.55, 0.2]
                } else {
                    [0.3, 0.75, 1.0]
                };
                let speed = self.beams.velocities[i];
                let at = place(self.beams.positions[i], HEIGHT * speed);
                ball(at, 0.018, color)
            })
            .collect();
        // Le champ électrique, sous le nuage.
        let cells = self.beams.field.len();
        all.extend((self.beams.field.iter().enumerate()).map(|(i, &field)| {
            let x = i as f64 / cells as f64 * self.beams.length;
            ball(place(x, -0.85 + 0.2 * field), 0.03, [0.3, 0.9, 0.4])
        }));
        all
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Kind;

    fn run(scene: &mut Scene, steps: u32) {
        (0..steps).for_each(|_| scene.step().unwrap());
    }

    #[test]
    fn the_tokamak_ignites_and_the_shield_holds() {
        let mut scene = Scene::new(Kind::Fusion).unwrap();
        // Vingt secondes de plasma.
        run(&mut scene, 1200);
        let state = scene.fusion.as_ref().unwrap().state().unwrap();
        assert!(state.fusion > 2e8, "{state:?}");
        assert!(scene.radiation.dose() < 1.0);
        // Trop dense : disjonction.
        scene.adjust(0, 6);
        run(&mut scene, 12);
        let lines = scene.fusion.as_ref().unwrap().lines();
        assert!(
            lines.iter().any(|l| l.starts_with("DISJONCTION")),
            "{lines:?}"
        );
        for _ in PRESETS {
            scene.adjust(1, 0);
            run(&mut scene, 60);
            assert!(scene.fusion.as_ref().unwrap().lines().len() >= 3);
        }
    }

    #[test]
    fn every_plasma_is_described() {
        let mut scene = Scene::new(Kind::Plasma).unwrap();
        for _ in GASES {
            run(&mut scene, 2);
            let bench = scene.plasma.as_ref().unwrap();
            let lines = bench.lines();
            assert!(lines.len() >= 8);
            println!("{}", lines.join(" | "));
            assert!(!bench.drawn().is_empty());
            scene.adjust(1, 0);
        }
    }
}
