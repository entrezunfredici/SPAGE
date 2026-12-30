//! La scène `relativite` : une orbite et de la lumière autour d'un trou noir, immobile ou en
//! rotation, les ondes de deux trous noirs qui se rejoignent, un voyage près de la vitesse de
//! la lumière, et une même poussée chez Newton et chez Einstein.
//! Les calculs viennent de `physics-relativity` ; les longueurs et les durées sont réduites.

use std::f64::consts::{PI, TAU};

use engine_core::{DQuat, DVec3};
use physics_relativity::schwarzschild::{
    Path, capture_impact, measured_advance, perihelion_advance,
};
use physics_relativity::special::{Particle, gamma};
use physics_relativity::{C, kerr, waves};

use super::{Drawn, Mesh, Visual};

const CENTER: DVec3 = DVec3::new(0.0, 0.0, 1.4);
/// Dans les scènes du trou noir, les longueurs sont en `GM/c²` : on prend `mu = c²`.
const UNIT: f64 = C * C;
/// Excentricité de l'orbite, et distance au plus près, en `GM/c²`.
const ECCENTRICITY: f64 = 0.5;
const NEAR: [f64; 7] = [12.0, 15.0, 20.0, 30.0, 50.0, 100.0, 200.0];
/// Taille de `GM/c²` à l'écran (m) pour la lumière, selon la masse.
const MASSES: [f64; 6] = [0.03, 0.05, 0.07, 0.1, 0.13, 0.16];
/// Vitesses du voyage, en parts de `c`, et distance de l'étoile en années de lumière.
const SPEEDS: [f64; 7] = [0.1, 0.5, 0.8, 0.9, 0.99, 0.999, 0.9999];
const FAR: f64 = 4.0;
/// Poussée : pesanteur terrestre ressentie, pendant tant d'années.
const PUSH: f64 = 9.806_65;
const SPAN: f64 = 4.0;
const YEAR: f64 = 3.155_76e7;
/// Rotations du trou noir, en parts de la plus rapide possible, et taille de `GM/c²` (m).
const SPINS: [f64; 6] = [0.0, 0.3, 0.5, 0.7, 0.9, 0.99];
const SPUN: f64 = 0.09;
/// Ondes : masses de chacun des deux trous noirs (masses solaires), leur distance (m, 410
/// Mpc), et l'écart où la formule cesse de valoir, en `GM/c²` de la masse totale (LIGO et
/// Virgo 2017 : au-delà de 150 Hz pour GW150914).
const PAIRS: [f64; 4] = [10.0, 20.0, 35.0, 60.0];
const AWAY: f64 = 410.0 * 3.085_677_581e22;
const CLOSEST: f64 = 3.4;
/// `GM` du Soleil, m³/s².
const SUN: f64 = 1.327_124_4e20;
/// Secondes de jeu pour la descente, et d'arrêt ensuite.
const SINK: f64 = 10.0;
const REST: f64 = 3.0;

const BLACK: [f32; 3] = [0.01, 0.01, 0.01];
const YELLOW: [f32; 3] = [0.98, 0.75, 0.12];
const BLUE: [f32; 3] = [0.15, 0.4, 0.9];
const RED: [f32; 3] = [0.85, 0.18, 0.1];
const GREY: [f32; 3] = [0.5, 0.5, 0.5];
const GREEN: [f32; 3] = [0.15, 0.65, 0.25];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Model {
    Orbit,
    Light,
    Spin,
    Waves,
    Travel,
    Push,
}

impl Model {
    const ALL: [Self; 6] = [
        Self::Orbit,
        Self::Light,
        Self::Spin,
        Self::Waves,
        Self::Travel,
        Self::Push,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Orbit => "ORBITE AUTOUR D UN TROU NOIR",
            Self::Light => "LUMIERE PRES D UN TROU NOIR",
            Self::Spin => "TROU NOIR EN ROTATION",
            Self::Waves => "ONDES GRAVITATIONNELLES",
            Self::Travel => "ALLER ET RETOUR VERS UNE ETOILE",
            Self::Push => "MEME POUSSEE: NEWTON ET EINSTEIN",
        }
    }

    /// Nombre de réglages, et celui de départ.
    fn settings(self) -> (usize, usize) {
        match self {
            Self::Orbit => (NEAR.len(), 3),
            Self::Light => (MASSES.len(), 2),
            Self::Spin => (SPINS.len(), 4),
            Self::Waves => (PAIRS.len(), 2),
            Self::Travel => (SPEEDS.len(), 2),
            Self::Push => (1, 0),
        }
    }
}

pub struct Relativity {
    model: Model,
    setting: usize,
    /// Temps de jeu écoulé, en s.
    time: f64,
    /// Orbite suivie, et ses points passés.
    path: Path,
    trail: Vec<DVec3>,
    advance: Option<f64>,
    /// Rayons de lumière, calculés au réglage.
    rays: Vec<Ray>,
    /// La particule poussée.
    particle: Particle,
}

impl Relativity {
    pub fn new() -> Self {
        Self::launch(Model::Orbit, Model::Orbit.settings().1)
    }

    fn launch(model: Model, setting: usize) -> Self {
        let near = NEAR[setting.min(NEAR.len() - 1)];
        let mut scene = Self {
            model,
            setting,
            time: 0.0,
            path: Path::orbit(UNIT, near, ECCENTRICITY),
            trail: Vec::new(),
            advance: None,
            rays: Vec::new(),
            particle: Particle::new(1.0, DVec3::ZERO),
        };
        match model {
            Model::Orbit => scene.advance = measured_advance(UNIT, near, ECCENTRICITY, 2000),
            Model::Light => scene.rays = rays(MASSES[setting]),
            Model::Spin => scene.rays = spun_rays(SPINS[setting]),
            Model::Waves | Model::Travel | Model::Push => {}
        }
        scene
    }

    /// Change d'essai, et son réglage, en crans.
    pub fn adjust(&mut self, next: i32, more: i32) {
        let count = Model::ALL.len() as i32;
        let rank = Model::ALL.iter().position(|&m| m == self.model);
        let rank = (rank.unwrap_or(0) as i32 + next).rem_euclid(count);
        let model = Model::ALL[rank as usize];
        let (options, start) = model.settings();
        let setting = if next != 0 {
            start
        } else {
            (self.setting as i32 + more).clamp(0, options as i32 - 1) as usize
        };
        if model != self.model || setting != self.setting {
            *self = Self::launch(model, setting);
        }
    }

    pub fn step(&mut self, time: f64) {
        self.time += time;
        match self.model {
            Model::Orbit => {
                // Un tour d'angle en 5 s.
                let step = TAU * time / 5.0;
                (0..8).for_each(|_| self.path.advance(step / 8.0));
                let at = self.orbit_point(self.path.radius(), self.path.angle);
                if self.trail.last().is_none_or(|p| p.distance(at) > 0.025) {
                    self.trail.push(at);
                    // Les derniers tours seulement.
                    let excess = self.trail.len().saturating_sub(900);
                    self.trail.drain(..excess);
                }
            }
            Model::Push => {
                // Une année en 3 s ; on recommence au bout de `SPAN` années.
                if self.time > SPAN * 3.0 {
                    self.time = time;
                    self.particle = Particle::new(1.0, DVec3::ZERO);
                }
                self.particle.push(DVec3::X * PUSH, time / 3.0 * YEAR);
            }
            Model::Light | Model::Spin | Model::Waves | Model::Travel => {}
        }
    }

    /// Point d'une orbite à l'écran : l'apogée newtonien tient à 1,3 m.
    fn orbit_point(&self, radius: Option<f64>, angle: f64) -> DVec3 {
        let scale = 1.3 / (NEAR[self.setting] * 3.0);
        let r = radius.unwrap_or(0.0) * scale;
        CENTER + DVec3::new(angle.cos(), 0.0, angle.sin()) * r
    }

    /// Voyage : années écoulées sur Terre, durée totale, et part de la route faite.
    fn voyage(&self) -> (f64, f64, f64) {
        let speed = SPEEDS[self.setting];
        let total = 2.0 * FAR / speed;
        // 10 s de jeu pour l'aller et retour, puis 2 s d'arrêt.
        let share = (self.time.rem_euclid(12.0) / 10.0).min(1.0);
        (share * total, total, share)
    }

    /// La descente des deux trous noirs à l'instant présent.
    fn fall(&self) -> Fall {
        Fall::new(
            PAIRS[self.setting],
            (self.time.rem_euclid(SINK + REST) / SINK).min(1.0),
        )
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines = vec![format!(
            "{}   (FLECHES GAUCHE ET DROITE)",
            self.model.name()
        )];
        match self.model {
            Model::Orbit => {
                let near = NEAR[self.setting];
                let degrees = 180.0 / PI;
                lines.push(format!(
                    "AU PLUS PRES: {near:.0} GM/C2 (FLECHES HAUT ET BAS), HORIZON A 2"
                ));
                let formula = degrees * perihelion_advance(UNIT, near * 2.0, ECCENTRICITY);
                lines.push(match self.advance {
                    Some(advance) => format!(
                        "LE POINT LE PLUS PROCHE TOURNE DE {:.1} DEGRES PAR TOUR",
                        degrees * advance
                    ),
                    None => "PLUS D ORBITE FERMEE".into(),
                });
                lines.push(format!("FORMULE DU CHAMP FAIBLE: {formula:.1} DEGRES"));
                lines.push("POUR MERCURE: 43 SECONDES D ARC PAR SIECLE".into());
                lines.push("EN GRIS: L ELLIPSE DE NEWTON, QUI SE REFERME".into());
            }
            Model::Light => {
                let count = self.rays.len();
                lines.push("MASSE DU TROU NOIR: FLECHES HAUT ET BAS".into());
                lines.push(format!(
                    "RAYONS VISANT A MOINS DE {:.2} GM/C2: CAPTURES (EN ROUGE)",
                    capture_impact(UNIT)
                ));
                lines.push(format!("{count} RAYONS PARALLELES VENANT DE LA GAUCHE"));
                lines.push("LE TROU NOIR EST DESSINE A SON HORIZON".into());
                lines.push("LE SOLEIL NE DEVIE QUE DE 1.75 SECONDE D ARC".into());
            }
            Model::Spin => {
                let spin = SPINS[self.setting];
                lines.push(format!(
                    "ROTATION: {spin} DU MAXIMUM, SENS DES AIGUILLES (FLECHES HAUT ET BAS)"
                ));
                lines.push(format!(
                    "HORIZON {:.2}   ERGOSPHERE (GRIS) {:.0}   EN GM/C2",
                    kerr::horizon(spin),
                    kerr::ERGOSPHERE
                ));
                lines.push(format!(
                    "DERNIERE ORBITE STABLE: {:.2} AVEC LE TROU (VERT), {:.2} CONTRE (BLEU)",
                    kerr::innermost_stable(spin, true),
                    kerr::innermost_stable(spin, false)
                ));
                lines.push(format!(
                    "ORBITE DE LA LUMIERE: {:.2} AVEC, {:.2} CONTRE",
                    kerr::photon_orbit(spin, true),
                    kerr::photon_orbit(spin, false)
                ));
                lines.push("EN ROUGE: LUMIERE CAPTUREE, SURTOUT A CONTRESENS".into());
            }
            Model::Waves => {
                let fall = self.fall();
                let mass = PAIRS[self.setting];
                lines.push(format!(
                    "DEUX TROUS NOIRS DE {mass:.0} SOLEILS A 410 MPC (FLECHES HAUT ET BAS)"
                ));
                lines.push(format!(
                    "ONDE: {:.0} HZ   ECART: {:.0} KM",
                    fall.frequency,
                    fall.separation / 1e3
                ));
                lines.push(format!(
                    "DEFORMATION DE L ESPACE: {:.2} E-21",
                    fall.strain * 1e21
                ));
                lines.push(format!(
                    "RENCONTRE DANS {:.0} MS   (RALENTI {:.0} FOIS)",
                    fall.left * 1e3,
                    SINK / fall.span
                ));
                lines.push("PULSAR DE HULSE ET TAYLOR: SA PERIODE PERD 76 US PAR AN".into());
            }
            Model::Travel => {
                let speed = SPEEDS[self.setting];
                let g = gamma(speed * C);
                let (earth, total, _) = self.voyage();
                lines.push(format!(
                    "VITESSE: {speed} C (FLECHES HAUT ET BAS)   ETOILE A {FAR:.0} ANNEES DE LUMIERE"
                ));
                lines.push(format!("FACTEUR DE LORENTZ: {g:.2}"));
                lines.push(format!("HORLOGE DE LA TERRE: {earth:.2} AN SUR {total:.2}"));
                lines.push(format!(
                    "HORLOGE DU VAISSEAU: {:.2} AN SUR {:.2}",
                    earth / g,
                    total / g
                ));
                lines.push(format!(
                    "VAISSEAU RACCOURCI A {:.0}% VU DE LA TERRE",
                    100.0 / g
                ));
            }
            Model::Push => {
                let years = self.time / 3.0;
                lines.push(format!(
                    "UNE PESANTEUR TERRESTRE RESSENTIE, DEPUIS {years:.2} AN"
                ));
                lines.push(format!("NEWTON (ROUGE): {:.2} C", PUSH * years * YEAR / C));
                lines.push(format!(
                    "EINSTEIN (BLEU): {:.3} C",
                    self.particle.velocity().x / C
                ));
                lines.push(format!(
                    "HORLOGE DU BORD: {:.2} AN",
                    self.particle.proper_time / YEAR
                ));
                lines.push("VERT: LA VITESSE DE LA LUMIERE".into());
            }
        }
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let body = |position, mesh, scale, color| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh,
                scale,
                color,
                opacity: 1.0,
                material: None,
            },
        };
        let ball = |at, radius, color| body(at, Mesh::Sphere, DVec3::splat(radius), color);
        let mut drawn = vec![super::sky()];
        match self.model {
            Model::Orbit => {
                let near = NEAR[self.setting];
                let horizon = 2.0 * 1.3 / (near * 3.0);
                drawn.push(ball(CENTER, horizon.max(0.02), BLACK));
                drawn.extend(ring(horizon.max(0.02)));
                drawn.extend(self.trail.iter().map(|&at| ball(at, 0.012, BLUE)));
                drawn.push(ball(
                    self.orbit_point(self.path.radius(), self.path.angle),
                    0.045,
                    YELLOW,
                ));
                drawn.extend((0..120).map(|k| {
                    let angle = f64::from(k) / 120.0 * TAU;
                    let r = near * (1.0 + ECCENTRICITY) / (1.0 + ECCENTRICITY * angle.cos());
                    ball(self.orbit_point(Some(r), angle), 0.008, GREY)
                }));
            }
            Model::Light => {
                let unit = MASSES[self.setting];
                drawn.push(ball(CENTER, 2.0 * unit, BLACK));
                drawn.extend(ring(2.0 * unit));
                let lead = self.time.rem_euclid(5.0) / 5.0;
                for ray in &self.rays {
                    let color = if ray.lost { RED } else { YELLOW };
                    let ray = &ray.points;
                    drawn.extend(ray.iter().map(|&at| ball(at, 0.01, color)));
                    let at = ((lead * 130.0) as usize).min(ray.len().saturating_sub(1));
                    drawn.extend(ray.get(at).map(|&at| ball(at, 0.022, color)));
                }
            }
            Model::Spin => {
                let spin = SPINS[self.setting];
                let horizon = SPUN * kerr::horizon(spin);
                drawn.push(ball(CENTER, horizon, BLACK));
                drawn.extend(ring(horizon));
                // Des cercles en pointillés : ergosphère, puis dernières orbites stables.
                for (radius, color) in [
                    (kerr::ERGOSPHERE, GREY),
                    (kerr::innermost_stable(spin, true), GREEN),
                    (kerr::innermost_stable(spin, false), BLUE),
                ] {
                    drawn.extend((0..60).map(|k| {
                        let (sin, cos) = (f64::from(k) / 60.0 * TAU).sin_cos();
                        let at = CENTER + DVec3::new(cos, 0.0, sin) * (radius * SPUN);
                        ball(at, 0.007, color)
                    }));
                }
                let lead = self.time.rem_euclid(5.0) / 5.0;
                for ray in &self.rays {
                    let color = if ray.lost { RED } else { YELLOW };
                    drawn.extend(ray.points.iter().map(|&at| ball(at, 0.009, color)));
                    let at = ((lead * 130.0) as usize).min(ray.points.len().saturating_sub(1));
                    drawn.extend(ray.points.get(at).map(|&at| ball(at, 0.022, color)));
                }
            }
            Model::Waves => {
                let fall = self.fall();
                // Au départ, 1,2 m entre les deux ; les boules sont à leurs horizons.
                let scale = 1.2 / fall.first;
                let hole = 2.0 * SUN * PAIRS[self.setting] / (C * C) * scale;
                let middle = CENTER + DVec3::Z * 0.45;
                if fall.left > fall.end {
                    let (sin, cos) = (0.5 * fall.phase).sin_cos();
                    let arm = DVec3::new(cos, 0.0, sin) * (0.5 * fall.separation * scale);
                    for at in [middle + arm, middle - arm] {
                        drawn.push(ball(at, hole, BLACK));
                        drawn.extend(ring_at(at, hole));
                    }
                } else {
                    drawn.push(ball(middle, 2.0 * hole, BLACK));
                    drawn.extend(ring_at(middle, 2.0 * hole));
                }
                // La déformation selon le temps, et l'instant présent.
                let at = |share: f64| {
                    let wave = fall.at(share);
                    let height = 0.4 * wave.strain / fall.strongest * wave.phase.cos();
                    DVec3::new(-1.9 + 3.8 * share, 0.0, 0.7 + height)
                };
                drawn.extend((0..700).map(|k| ball(at(f64::from(k) / 700.0), 0.008, YELLOW)));
                drawn.push(ball(at(fall.share), 0.03, RED));
            }
            Model::Travel => {
                let (_, _, share) = self.voyage();
                let g = gamma(SPEEDS[self.setting] * C);
                let way = if share < 0.5 {
                    2.0 * share
                } else {
                    2.0 - 2.0 * share
                };
                let (left, right) = (-1.6, 1.6);
                let z = CENTER.z;
                drawn.push(ball(DVec3::new(left, 0.0, z), 0.18, BLUE));
                drawn.push(ball(DVec3::new(right, 0.0, z), 0.22, YELLOW));
                let at = DVec3::new(left + 0.3 + (right - left - 0.6) * way, 0.0, z);
                let size = DVec3::new(0.2 / g, 0.08, 0.06);
                drawn.push(body(at, Mesh::Cube, size, GREY));
                // Les deux horloges : une barre par année écoulée.
                let (earth, _, _) = self.voyage();
                for (years, height, color) in [(earth, 0.75, BLUE), (earth / g, 0.55, GREY)] {
                    // La barre pleine vaut le voyage le plus long, sur Terre.
                    let longest = 2.0 * FAR / SPEEDS[0].max(SPEEDS[self.setting]);
                    let half = (1.5 * years / longest).max(0.002);
                    let at = DVec3::new(-1.5 + half, 0.0, height);
                    drawn.push(body(at, Mesh::Cube, DVec3::new(half, 0.04, 0.05), color));
                }
            }
            Model::Push => {
                let years = self.time / 3.0;
                // 3 m de barre pour deux fois la vitesse de la lumière.
                let bar = |speed: f64, height: f64, color| {
                    let half = (0.75 * speed / C).clamp(0.002, 1.8);
                    let at = DVec3::new(-1.5 + half, 0.0, height);
                    body(at, Mesh::Cube, DVec3::new(half, 0.08, 0.1), color)
                };
                drawn.push(bar(PUSH * years * YEAR, 1.7, RED));
                drawn.push(bar(self.particle.velocity().x, 1.2, BLUE));
                let limit = DVec3::new(0.0, 0.0, 1.45);
                drawn.push(body(limit, Mesh::Cube, DVec3::new(0.01, 0.05, 0.5), GREEN));
            }
        }
        drawn
    }
}

/// Deux trous noirs égaux à la part `share` de leur descente.
struct Fall {
    mass: f64,
    share: f64,
    /// Secondes avant la rencontre, à l'instant et à la fin du calcul, et durée suivie.
    left: f64,
    end: f64,
    span: f64,
    frequency: f64,
    separation: f64,
    /// Écart au départ.
    first: f64,
    strain: f64,
    strongest: f64,
    phase: f64,
}

impl Fall {
    /// `mass` : celle de chacun, en masses solaires.
    fn new(mass: f64, share: f64) -> Self {
        let gm = mass * SUN;
        let chirp = waves::chirp(gm, gm);
        // Fréquence de l'onde quand les corps sont à `CLOSEST` l'un de l'autre.
        let last = C.powi(3) / (PI * 2.0 * gm * CLOSEST.powf(1.5));
        let first = last / 6.0;
        let (start, end) = (
            waves::time_left(chirp, first),
            waves::time_left(chirp, last),
        );
        let left = start - share * (start - end);
        let frequency = waves::frequency(chirp, left);
        Self {
            mass,
            share,
            left,
            end,
            span: start - end,
            frequency,
            separation: waves::separation(2.0 * gm, frequency),
            first: waves::separation(2.0 * gm, first),
            strain: waves::strain(gm, gm, frequency, AWAY),
            strongest: waves::strain(gm, gm, last, AWAY),
            phase: waves::phase(chirp, left),
        }
    }

    /// La même descente à une autre part.
    fn at(&self, share: f64) -> Self {
        Self::new(self.mass, share)
    }
}

/// Liseré autour d'un trou noir : sans lui, noir sur fond sombre, il ne se voit pas. Ce n'est
/// pas de la lumière calculée.
fn ring(radius: f64) -> impl Iterator<Item = Drawn> {
    ring_at(CENTER, radius)
}

fn ring_at(center: DVec3, radius: f64) -> impl Iterator<Item = Drawn> {
    (0..48).map(move |k| {
        let (sin, cos) = (f64::from(k) / 48.0 * TAU).sin_cos();
        Drawn {
            position: center + DVec3::new(cos, 0.0, sin) * radius,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Sphere,
                scale: DVec3::splat(0.008),
                color: [0.95, 0.45, 0.1],
                opacity: 1.0,
                material: None,
            },
        }
    })
}

struct Ray {
    points: Vec<DVec3>,
    /// Passé sous l'horizon.
    lost: bool,
}

/// Rayons parallèles venant de la gauche, un point tous les 5 cm à l'écran, `unit` étant la
/// taille de `GM/c²`.
fn rays(unit: f64) -> Vec<Ray> {
    (-9..=9)
        .filter(|&k| k != 0)
        .map(|k| {
            let height = f64::from(k) * 0.14;
            let mut path = Path::light(UNIT, height.abs() / unit);
            let mut points: Vec<DVec3> = Vec::new();
            let mut lost = false;
            while path.angle < 3.0 * TAU && points.len() < 400 {
                path.advance(0.001);
                let Some(r) = path.radius() else { break };
                let (sin, cos) = path.angle.sin_cos();
                let flat = DVec3::new(-cos, 0.0, sin * height.signum()) * (r * unit);
                let inside = flat.x.abs() < 2.4 && flat.z.abs() < 1.35;
                if inside
                    && points
                        .last()
                        .is_none_or(|p| p.distance(CENTER + flat) > 0.05)
                {
                    points.push(CENTER + flat);
                }
                lost = r < 2.0;
                if lost || (!inside && !points.is_empty()) {
                    break;
                }
            }
            Ray { points, lost }
        })
        .collect()
}

/// Les mêmes rayons autour d'un trou en rotation, qui tourne à l'écran dans le sens des
/// aiguilles : ceux du haut vont avec lui.
fn spun_rays(spin: f64) -> Vec<Ray> {
    let edge = kerr::horizon(spin) * 1.02;
    (-9..=9)
        .filter(|&k| k != 0)
        .map(|k| {
            let mut path = kerr::Ray::new(spin, f64::from(k) * 0.14 / SPUN, 60.0);
            let mut points: Vec<DVec3> = Vec::new();
            let mut lost = false;
            while path.angle.abs() < 3.0 * TAU && points.len() < 400 {
                path.advance(0.004 * (path.r - 1.0).max(0.05));
                let (sin, cos) = path.angle.sin_cos();
                let flat = DVec3::new(-cos, 0.0, sin) * (path.r * SPUN);
                let inside = flat.x.abs() < 2.4 && flat.z.abs() < 1.35;
                if inside
                    && points
                        .last()
                        .is_none_or(|p| p.distance(CENTER + flat) > 0.05)
                {
                    points.push(CENTER + flat);
                }
                lost = path.r <= edge;
                if lost || (!inside && path.speed > 0.0) {
                    break;
                }
            }
            Ray { points, lost }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_trial_runs_at_every_setting() {
        let mut scene = Relativity::new();
        for model in Model::ALL {
            assert_eq!(scene.model, model);
            scene.adjust(0, -100);
            for _ in 0..model.settings().0 {
                (0..2000).for_each(|_| scene.step(1.0 / 120.0));
                assert_eq!(scene.lines().len(), 6, "{:?}", scene.lines());
                assert!(
                    scene
                        .drawn()
                        .iter()
                        .all(|d| { d.position.is_finite() && d.visual.scale.min_element() > 0.0 })
                );
                scene.adjust(0, 1);
            }
            scene.adjust(1, 0);
        }
    }

    #[test]
    fn the_closest_orbit_still_closes_and_turns_more_than_the_farthest() {
        let mut scene = Relativity::new();
        scene.adjust(0, -100);
        let near = scene.advance.expect("orbite liée");
        scene.adjust(0, 100);
        let far = scene.advance.expect("orbite liée");
        assert!(near > 10.0 * far, "{near} {far}");
    }

    #[test]
    fn aimed_close_light_is_lost_and_the_rest_passes() {
        let rays = rays(MASSES[2]);
        // √27 × 0,07 = 0,36 m : deux rayons de chaque côté tombent.
        assert_eq!(rays.iter().filter(|r| r.lost).count(), 4);
        assert!(rays.iter().all(|r| r.points.len() > 10));
    }

    #[test]
    fn a_spinning_hole_swallows_more_light_against_its_turn() {
        let lost = |spin: f64, top: bool| {
            let rays = spun_rays(spin);
            let half = if top { &rays[9..] } else { &rays[..9] };
            half.iter().filter(|r| r.lost).count()
        };
        assert_eq!(lost(0.0, true), lost(0.0, false));
        assert!(lost(0.99, true) < lost(0.99, false));
    }

    #[test]
    fn the_pair_like_gw150914_ends_near_150_hertz() {
        let (start, end) = (Fall::new(35.0, 0.0), Fall::new(35.0, 1.0));
        assert!((140.0..155.0).contains(&end.frequency), "{}", end.frequency);
        assert!(start.separation > end.separation && start.strain < end.strain);
        assert!((0.3..0.6).contains(&start.span), "{}", start.span);
    }
}
