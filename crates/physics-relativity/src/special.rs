//! Relativité restreinte. Toute vitesse doit être plus petite que `c` en norme ;
//! les fonctions rendent sinon une valeur non finie.

use engine_core::DVec3;

use crate::C;

/// Facteur de Lorentz `γ = 1 / √(1 − v²/c²)` à la vitesse `speed` (m/s).
pub fn gamma(speed: f64) -> f64 {
    let beta = speed / C;
    1.0 / ((1.0 - beta) * (1.0 + beta)).sqrt()
}

/// Vitesse, dans un référentiel, d'un corps de vitesse `u` dans un référentiel
/// qui s'y déplace à `v`. Aucune composition n'atteint `c`.
pub fn add_velocities(v: DVec3, u: DVec3) -> DVec3 {
    let Some(along) = v.try_normalize() else {
        return u;
    };
    let parallel = along * u.dot(along);
    let across = u - parallel;
    (v + parallel + across / gamma(v.length())) / (1.0 + v.dot(u) / (C * C))
}

/// Événement : instant (s) et lieu (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Event {
    /// Instant, s.
    pub time: f64,
    /// Lieu, m.
    pub place: DVec3,
}

impl Event {
    /// Le même événement vu d'un référentiel en mouvement à la vitesse `v`,
    /// origines confondues à `t = 0` (transformation de Lorentz).
    pub fn seen_from(self, v: DVec3) -> Self {
        let Some(along) = v.try_normalize() else {
            return self;
        };
        let (g, speed) = (gamma(v.length()), v.length());
        let x = self.place.dot(along);
        Self {
            time: g * (self.time - speed * x / (C * C)),
            place: self.place + along * (g * (x - speed * self.time) - x),
        }
    }

    /// Intervalle `c²t² − x²` (m²), le même dans tous les référentiels.
    pub fn interval(self) -> f64 {
        (C * self.time).powi(2) - self.place.length_squared()
    }
}

/// Particule de masse au repos non nulle, décrite par sa quantité de mouvement :
/// la vitesse qu'on en tire reste toujours sous `c`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    /// Masse au repos, kg.
    pub mass: f64,
    /// Lieu, m.
    pub position: DVec3,
    /// Quantité de mouvement `p = γ m v`, kg m/s.
    pub momentum: DVec3,
    /// Temps marqué par une horloge emportée, s.
    pub proper_time: f64,
}

impl Particle {
    /// Particule à l'origine, à la vitesse `velocity`.
    pub fn new(mass: f64, velocity: DVec3) -> Self {
        Self {
            mass,
            position: DVec3::ZERO,
            momentum: mass * gamma(velocity.length()) * velocity,
            proper_time: 0.0,
        }
    }

    /// Facteur de Lorentz, tiré de `p` : sans perte de précision près de `c`.
    pub fn gamma(&self) -> f64 {
        1.0_f64.hypot(self.momentum.length() / (self.mass * C))
    }

    /// Vitesse, m/s.
    pub fn velocity(&self) -> DVec3 {
        self.momentum / (self.mass * self.gamma())
    }

    /// Énergie totale `γ m c²`, J.
    pub fn energy(&self) -> f64 {
        self.gamma() * self.mass * C * C
    }

    /// Énergie cinétique `(γ − 1) m c²`, J, écrite pour rester juste à petite
    /// vitesse.
    pub fn kinetic_energy(&self) -> f64 {
        self.momentum.length_squared() / (self.mass * (self.gamma() + 1.0))
    }

    /// Avance de `h` (s, temps du référentiel) sous une force constante pendant
    /// le pas : `dp/dt = F` exact, lieu et temps propre par la règle de Simpson.
    pub fn push(&mut self, force: DVec3, h: f64) {
        let at = |share: f64| {
            let mut p = *self;
            p.momentum += force * h * share;
            p
        };
        let samples = [(1.0, *self), (4.0, at(0.5)), (1.0, at(1.0))];
        for (weight, p) in samples {
            self.position += p.velocity() * (weight * h / 6.0);
            self.proper_time += weight * h / (6.0 * p.gamma());
        }
        self.momentum += force * h;
    }

    /// Avance de `h` dans un champ magnétique uniforme `field` (T), charge
    /// `charge` (C) : `p` tourne sans changer de longueur, à la pulsation
    /// `q B / (γ m)`. Solution exacte.
    pub fn turn(&mut self, charge: f64, field: DVec3, h: f64) {
        let g = self.gamma();
        self.proper_time += h / g;
        let Some(axis) = field.try_normalize() else {
            self.position += self.velocity() * h;
            return;
        };
        let rate = -charge * field.length() / (g * self.mass);
        let angle = rate * h;
        let along = axis * self.momentum.dot(axis);
        let across = self.momentum - along;
        let side = axis.cross(across);
        let turned = across * angle.cos() + side * angle.sin();
        let moved = if angle == 0.0 {
            across * h
        } else {
            (across * angle.sin() + side * (1.0 - angle.cos())) / rate
        };
        self.position += (along * h + moved) / (g * self.mass);
        self.momentum = along + turned;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) {
        assert!((a - b).abs() <= tolerance * b.abs().max(1.0), "{a} {b}");
    }

    #[test]
    fn velocities_never_reach_light() {
        let v = DVec3::X * 0.9 * C;
        close(add_velocities(v, v).x, 1.8 / 1.81 * C, 1e-15);
        close(add_velocities(v, DVec3::X * C).x, C, 1e-15);
        // De la lumière envoyée de travers garde la vitesse c.
        close(add_velocities(v, DVec3::Y * C).length(), C, 1e-15);
        close(
            add_velocities(DVec3::X * 30.0, DVec3::X * 20.0).x,
            50.0,
            1e-12,
        );
    }

    #[test]
    fn a_boost_keeps_the_interval_and_is_undone_by_its_opposite() {
        let event = Event {
            time: 3.0,
            place: DVec3::new(1e8, 2e8, -5e7),
        };
        let v = DVec3::new(0.5, -0.3, 0.2) * C;
        let seen = event.seen_from(v);
        close(seen.interval(), event.interval(), 1e-13);
        let back = seen.seen_from(-v);
        close(back.time, event.time, 1e-13);
        close(back.place.distance(event.place) / 1e8, 0.0, 1e-13);
    }

    #[test]
    fn a_moving_clock_runs_slow() {
        let v = DVec3::X * 0.6 * C;
        // Le tic d'une horloge qui se déplace à v, vu de son propre référentiel.
        let tick = Event {
            time: 10.0,
            place: v * 10.0,
        };
        let own = tick.seen_from(v);
        close(own.time, 10.0 / gamma(v.length()), 1e-15);
        close(own.place.length() / C, 0.0, 1e-15);
        close(gamma(0.6 * C), 1.25, 1e-15);
    }

    /// Accélération propre constante : hyperbole de Tong, éq. (7.32) et (7.33).
    #[test]
    fn a_constant_force_follows_the_hyperbola() {
        let (mass, a) = (2.0, 9.81);
        let end = 3.0e7;
        let steps = 2000;
        let mut p = Particle::new(mass, DVec3::ZERO);
        for _ in 0..steps {
            p.push(DVec3::X * mass * a, end / f64::from(steps));
        }
        let ratio = a * end / C;
        close(p.velocity().x, a * end / 1.0_f64.hypot(ratio), 1e-14);
        close(
            p.position.x,
            C * C / a * (1.0_f64.hypot(ratio) - 1.0),
            1e-12,
        );
        close(p.proper_time, C / a * ratio.asinh(), 1e-12);
    }

    #[test]
    fn slow_particles_obey_newton() {
        let p = Particle::new(3.0, DVec3::X * 100.0);
        close(p.kinetic_energy(), 0.5 * 3.0 * 1e4, 1e-12);
        close(p.momentum.x, 300.0, 1e-12);
        close(p.energy() / (3.0 * C * C), 1.0, 1e-12);
    }

    #[test]
    fn a_magnetic_field_bends_without_work() {
        // Électron à 0,99 c dans 1 T : rayon γ m v / (q B).
        let (mass, charge) = (9.109_383_7e-31, -1.602_176_634e-19_f64);
        let mut p = Particle::new(mass, DVec3::X * 0.99 * C);
        let radius = p.momentum.length() / charge.abs();
        let energy = p.energy();
        let turn = std::f64::consts::TAU * p.gamma() * mass / charge.abs();
        let mut farthest: f64 = 0.0;
        for _ in 0..1000 {
            p.turn(charge, DVec3::Z, turn / 1000.0);
            farthest = farthest.max(p.position.length());
        }
        close(p.energy() / energy, 1.0, 1e-12);
        close(farthest / (2.0 * radius), 1.0, 1e-9);
        assert!(p.position.length() < 1e-9 * radius);
        close(p.proper_time, turn / gamma(0.99 * C), 1e-12);
    }

    /// Coût d'une poussée relativiste contre celui d'un pas newtonien. En release :
    /// `cargo test --release -p physics-relativity cost -- --ignored --nocapture`.
    #[test]
    #[ignore = "mesure"]
    fn cost_against_a_newtonian_step() {
        use std::hint::black_box;
        let (steps, h) = (20_000_000_u32, 1e-3);
        let force = DVec3::new(1.0, 2.0, 3.0);
        let start = std::time::Instant::now();
        let (mut position, mut velocity) = (DVec3::ZERO, DVec3::ZERO);
        for _ in 0..steps {
            velocity += black_box(force) / 2.0 * h;
            position += velocity * h;
        }
        black_box((position, velocity));
        let newton = start.elapsed().as_secs_f64();
        let start = std::time::Instant::now();
        let mut particle = Particle::new(2.0, DVec3::ZERO);
        for _ in 0..steps {
            particle.push(black_box(force), h);
        }
        black_box(particle);
        let einstein = start.elapsed().as_secs_f64();
        let each = 1e9 / f64::from(steps);
        println!(
            "Newton {:.2} ns par pas, relativité {:.2} ns",
            newton * each,
            einstein * each
        );
    }
}
