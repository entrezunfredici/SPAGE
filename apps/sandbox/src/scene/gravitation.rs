//! La scène `gravitation` : des astres qui s'attirent, à leurs masses et distances réelles.
//! Les trajectoires viennent de `physics-gravitation` ; le temps est accéléré, et les
//! boules sont dessinées bien plus grosses que des astres.

use std::collections::VecDeque;

use engine_core::{DQuat, DVec3};
use physics_gravitation::{Body, G, SUN_GM, System, circular_speed, period};

use super::{Drawn, Mesh, Visual};

/// Unité astronomique (m), année (s) et masse du Soleil (kg).
const AU: f64 = 1.495_978_707e11;
const YEAR: f64 = 3.155_76e7;
const SUN: f64 = SUN_GM / G;
/// Mètres à l'écran par unité astronomique, et secondes de jeu par année.
const SCALE: f64 = 0.7;
const PACE: f64 = 8.0;
/// Sous-pas par pas de jeu.
const SPLIT: u32 = 16;
/// Centre du dessin : un plan vertical face à la caméra.
const CENTER: DVec3 = DVec3::new(0.0, 0.0, 1.5);
/// Au-delà (m à l'écran), l'essai recommence.
const EDGE: f64 = 6.0;
/// Points de trace par astre, et pas de jeu entre deux.
const TRAIL: usize = 240;
const SPACING: u32 = 4;
/// Vitesse de départ, en parts de la vitesse circulaire.
const SPEEDS: [f64; 2] = [0.5, 1.5];
const NOTCH: f64 = 0.05;

const YELLOW: [f32; 3] = [0.98, 0.75, 0.12];
const BLUE: [f32; 3] = [0.15, 0.4, 0.9];
const RED: [f32; 3] = [0.85, 0.18, 0.1];
const GREEN: [f32; 3] = [0.15, 0.65, 0.25];
const COLORS: [[f32; 3]; 3] = [YELLOW, BLUE, RED];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Model {
    Planet,
    Binary,
    Three,
}

impl Model {
    const ALL: [Self; 3] = [Self::Planet, Self::Binary, Self::Three];

    fn name(self) -> &'static str {
        match self {
            Self::Planet => "UNE PLANETE ET LE SOLEIL",
            Self::Binary => "DEUX ETOILES",
            Self::Three => "TROIS ETOILES (CHAOS)",
        }
    }

    /// Les astres au départ, centre de masse immobile ; les vitesses sont
    /// celles d'un cercle multipliées par `share`.
    fn bodies(self, share: f64) -> Vec<Body> {
        let body = |mass: f64, size: f64, x: f64, z: f64, v: DVec3| {
            Body::new(mass * SUN, size * AU, DVec3::new(x, 0.0, z) * AU, v)
        };
        let speed = |mass: f64, r: f64| share * circular_speed(mass * SUN_GM, r * AU);
        let mut bodies = match self {
            Self::Planet => vec![
                body(1.0, 0.1, 0.0, 0.0, DVec3::ZERO),
                body(3e-6, 0.04, 1.0, 0.0, DVec3::Z * speed(1.0, 1.0)),
            ],
            Self::Binary => {
                let v = speed(1.5, 1.4);
                vec![
                    body(1.0, 0.1, -1.4 / 3.0, 0.0, DVec3::Z * (-v / 3.0)),
                    body(0.5, 0.08, 2.8 / 3.0, 0.0, DVec3::Z * (v * 2.0 / 3.0)),
                ]
            }
            Self::Three => {
                // Aux sommets d'un triangle, un peu faussé : la suite est chaotique.
                let v = speed(1.0, 1.6);
                vec![
                    body(1.0, 0.08, 0.0, 0.95, DVec3::X * (-v)),
                    body(0.9, 0.08, -0.82, -0.47, DVec3::new(0.5, 0.0, -0.866) * v),
                    body(0.8, 0.08, 0.85, -0.45, DVec3::new(0.5, 0.0, 0.866) * v),
                ]
            }
        };
        let total: f64 = bodies.iter().map(Body::mass).sum();
        let drift: DVec3 = (bodies.iter())
            .map(|b| b.velocity * (b.mass() / total))
            .sum();
        // La planète est si légère que l'étoile reste au centre du dessin.
        bodies.iter_mut().for_each(|b| b.velocity -= drift);
        bodies
    }
}

pub struct Gravitation {
    model: Model,
    share: f64,
    system: System,
    start: f64,
    /// Temps écoulé, en années.
    years: f64,
    trails: Vec<VecDeque<DVec3>>,
    count: u32,
}

impl Gravitation {
    pub fn new() -> Self {
        Self::launch(Model::Planet, 1.0)
    }

    fn launch(model: Model, share: f64) -> Self {
        let system = System::new(model.bodies(share)).expect("masses positives");
        let count = system.bodies().len();
        Self {
            model,
            share,
            start: system.energy(),
            system,
            years: 0.0,
            trails: vec![VecDeque::new(); count],
            count: 0,
        }
    }

    /// Change d'essai, et la vitesse de départ, en crans : tout recommence.
    pub fn adjust(&mut self, next: i32, faster: i32) {
        let count = Model::ALL.len() as i32;
        let rank = Model::ALL.iter().position(|&m| m == self.model);
        let rank = (rank.unwrap_or(0) as i32 + next).rem_euclid(count);
        let [low, high] = SPEEDS;
        // Arrondi au cran : 1 reste exactement 1.
        let notches = (self.share / NOTCH).round() + f64::from(faster);
        let share = (notches * NOTCH).clamp(low, high);
        *self = Self::launch(Model::ALL[rank as usize], share);
    }

    pub fn step(&mut self, time: f64) {
        let h = time / PACE * YEAR / f64::from(SPLIT);
        let before = self.system.bodies().len();
        (0..SPLIT).for_each(|_| self.system.step(h));
        self.years += time / PACE;
        let bodies = self.system.bodies();
        if bodies.len() != before {
            self.trails = vec![VecDeque::new(); bodies.len()];
        }
        self.count += 1;
        if self.count.is_multiple_of(SPACING) {
            for (trail, body) in self.trails.iter_mut().zip(bodies) {
                trail.push_back(place(body.position));
                if trail.len() > TRAIL {
                    trail.pop_front();
                }
            }
        }
        if bodies
            .iter()
            .any(|b| place(b.position).distance(CENTER) > EDGE)
        {
            *self = Self::launch(self.model, self.share);
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let bodies = self.system.bodies();
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.model.name()),
            format!(
                "VITESSE DE DEPART: {:.2} FOIS CELLE DU CERCLE (FLECHES HAUT ET BAS)",
                self.share
            ),
            format!("TEMPS: {:.2} AN   (1 AN = {PACE:.0} S)", self.years),
        ];
        if let [a, b] = bodies {
            let (mu, r) = (a.gm + b.gm, a.position.distance(b.position));
            let v = a.velocity.distance(b.velocity);
            lines.push(format!(
                "ECART: {:.2} UA   VITESSE: {:.1} KM/S",
                r / AU,
                v / 1e3
            ));
            // Force vive : 1/a = 2/r - v²/mu, négatif si les astres se quittent.
            let inverse = 2.0 / r - v * v / mu;
            lines.push(if inverse > 0.0 {
                format!(
                    "ORBITE FERMEE, PERIODE: {:.2} AN",
                    period(mu, 1.0 / inverse) / YEAR
                )
            } else {
                "VITESSE DE LIBERATION DEPASSEE: ILS SE QUITTENT".into()
            });
        } else {
            lines.push(format!("ASTRES RESTANTS: {}", bodies.len()));
        }
        lines.push(if bodies.len() < 2 {
            "LES ASTRES SE SONT REUNIS".into()
        } else {
            format!(
                "ECART D ENERGIE DEPUIS LE DEPART: {:.3}%",
                100.0 * ((self.system.energy() - self.start) / self.start).abs()
            )
        });
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let ball = |position, radius, color| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Sphere,
                scale: DVec3::splat(radius),
                color,
                opacity: 1.0,
                material: None,
            },
        };
        let mut drawn = vec![super::sky()];
        for ((body, trail), color) in self.system.bodies().iter().zip(&self.trails).zip(COLORS) {
            drawn.push(ball(place(body.position), body.radius / AU * SCALE, color));
            drawn.extend(trail.iter().map(|&at| ball(at, 0.012, color)));
        }
        if self.model == Model::Planet {
            // Le cercle d'une unité astronomique, pour comparer.
            drawn.extend((0..90).map(|k| {
                let (sin, cos) = (f64::from(k) / 90.0 * std::f64::consts::TAU).sin_cos();
                ball(CENTER + DVec3::new(cos, 0.0, sin) * SCALE, 0.008, GREEN)
            }));
        }
        drawn
    }
}

/// Lieu à l'écran d'une position en mètres.
fn place(position: DVec3) -> DVec3 {
    CENTER + position * (SCALE / AU)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(scene: &mut Gravitation, seconds: f64) {
        (0..(seconds * 120.0) as u32).for_each(|_| scene.step(1.0 / 120.0));
    }

    #[test]
    fn a_circular_start_takes_one_year_and_keeps_its_energy() {
        let mut scene = Gravitation::new();
        run(&mut scene, PACE);
        let lines = scene.lines();
        assert!(lines[4].contains("PERIODE: 1.00 AN"), "{lines:?}");
        assert!(lines[5].contains("0.000%"), "{lines:?}");
        let planet = scene.system.bodies()[1];
        assert!((planet.position.x / AU - 1.0).abs() < 1e-3);
    }

    #[test]
    fn every_trial_runs_at_every_speed() {
        let mut scene = Gravitation::new();
        for _ in Model::ALL {
            scene.adjust(0, -100);
            for _ in 0..=20 {
                run(&mut scene, 3.0 * PACE);
                assert!(scene.drawn().iter().all(|d| d.position.is_finite()));
                assert!(scene.lines().len() >= 5);
                scene.adjust(0, 1);
            }
            scene.adjust(1, 0);
        }
        assert_eq!(scene.share, SPEEDS[1]);
    }
}
