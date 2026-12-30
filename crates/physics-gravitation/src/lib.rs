//! Attraction newtonienne entre des corps ponctuels : `F = G m₁ m₂ / d²`.
//! Unités SI. Fiche : `.agents/knowledge/physics/mechanics/gravitation.md`.
//!
//! La pesanteur uniforme des scènes est ailleurs (`physics-dynamics`) : entre
//! deux objets d'une pièce, l'attraction mutuelle ne se voit pas.

mod kepler;

use engine_core::DVec3;

pub use kepler::{Orbit, circular_speed, escape_speed, period};

/// Constante de gravitation en m³/(kg s²), CODATA 2022 (incertitude `2,2e-5`).
pub const G: f64 = 6.674_30e-11;

/// Paramètre gravitationnel `G M` du Soleil en m³/s² (JPL, DE440), mieux connu
/// que `G` et la masse séparément.
pub const SUN_GM: f64 = 1.327_124_400_412_794e20;

/// Corps attirant et attiré : une boule dont seul le centre compte.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// Paramètre gravitationnel `G m`, m³/s².
    pub gm: f64,
    /// Rayon (m) : deux corps qui se recouvrent se réunissent.
    pub radius: f64,
    /// Position du centre, m.
    pub position: DVec3,
    /// Vitesse, m/s.
    pub velocity: DVec3,
}

impl Body {
    /// Corps de masse `mass` (kg).
    pub fn new(mass: f64, radius: f64, position: DVec3, velocity: DVec3) -> Self {
        Self {
            gm: G * mass,
            radius,
            position,
            velocity,
        }
    }

    /// Masse en kg.
    pub fn mass(&self) -> f64 {
        self.gm / G
    }
}

/// Valeur refusée à la création d'un système.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidBody;

impl std::fmt::Display for InvalidBody {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("masse et rayon positifs, position et vitesse finies")
    }
}

impl std::error::Error for InvalidBody {}

/// Corps qui s'attirent tous deux à deux.
#[derive(Debug, Clone, PartialEq)]
pub struct System {
    bodies: Vec<Body>,
    accelerations: Vec<DVec3>,
}

impl System {
    /// Les corps qui se recouvrent sont réunis dès le départ.
    pub fn new(bodies: Vec<Body>) -> Result<Self, InvalidBody> {
        let valid = |b: &Body| {
            b.gm > 0.0
                && b.gm.is_finite()
                && b.radius > 0.0
                && b.radius.is_finite()
                && b.position.is_finite()
                && b.velocity.is_finite()
        };
        if !bodies.iter().all(valid) {
            return Err(InvalidBody);
        }
        let mut system = Self {
            bodies,
            accelerations: Vec::new(),
        };
        system.merge();
        system.accelerations = system.pulls();
        Ok(system)
    }

    /// Les corps, dans l'ordre donné, moins ceux qu'un autre a absorbés.
    pub fn bodies(&self) -> &[Body] {
        &self.bodies
    }

    /// Avance de `h` secondes par saute-mouton (Verlet des vitesses), d'ordre 2,
    /// symplectique et réversible : l'énergie oscille sans dériver, la quantité
    /// de mouvement et le moment cinétique sont conservés à l'arrondi près.
    pub fn step(&mut self, h: f64) {
        for (body, &a) in self.bodies.iter_mut().zip(&self.accelerations) {
            body.velocity += 0.5 * h * a;
            body.position += h * body.velocity;
        }
        let merged = self.merge();
        self.accelerations = self.pulls();
        // Après une réunion, la liste a changé mais la demi-impulsion reste due.
        for (body, &a) in self.bodies.iter_mut().zip(&self.accelerations) {
            body.velocity += 0.5 * h * a;
        }
        debug_assert!(!merged || self.accelerations.len() == self.bodies.len());
    }

    fn pulls(&self) -> Vec<DVec3> {
        let mut pulls = vec![DVec3::ZERO; self.bodies.len()];
        for (i, a) in self.bodies.iter().enumerate() {
            for (j, b) in self.bodies.iter().enumerate().skip(i + 1) {
                let apart = b.position - a.position;
                let d = apart.length();
                let unit = apart / (d * d * d);
                pulls[i] += b.gm * unit;
                pulls[j] -= a.gm * unit;
            }
        }
        pulls
    }

    /// Réunit les corps qui se recouvrent : choc parfaitement mou, qui garde la
    /// masse, la quantité de mouvement et le volume, mais perd de l'énergie.
    fn merge(&mut self) -> bool {
        let mut merged = false;
        let mut i = 0;
        while i < self.bodies.len() {
            let a = self.bodies[i];
            let touching = (i + 1..self.bodies.len()).find(|&j| {
                let b = &self.bodies[j];
                a.position.distance(b.position) < a.radius + b.radius
            });
            let Some(j) = touching else {
                i += 1;
                continue;
            };
            let b = self.bodies.remove(j);
            let gm = a.gm + b.gm;
            let mean = |x: DVec3, y: DVec3| (x * a.gm + y * b.gm) / gm;
            self.bodies[i] = Body {
                gm,
                radius: (a.radius.powi(3) + b.radius.powi(3)).cbrt(),
                position: mean(a.position, b.position),
                velocity: mean(a.velocity, b.velocity),
            };
            merged = true;
        }
        merged
    }

    /// Énergie cinétique plus énergie potentielle `−Σ G m₁ m₂ / d`, J.
    pub fn energy(&self) -> f64 {
        let mut energy = 0.0;
        for (i, a) in self.bodies.iter().enumerate() {
            energy += 0.5 * a.mass() * a.velocity.length_squared();
            for b in &self.bodies[i + 1..] {
                energy -= a.gm * b.mass() / a.position.distance(b.position);
            }
        }
        energy
    }

    /// Quantité de mouvement totale, kg m/s.
    pub fn momentum(&self) -> DVec3 {
        self.bodies.iter().map(|b| b.mass() * b.velocity).sum()
    }

    /// Moment cinétique total à l'origine, kg m²/s.
    pub fn angular_momentum(&self) -> DVec3 {
        (self.bodies.iter())
            .map(|b| b.mass() * b.position.cross(b.velocity))
            .sum()
    }
}

#[cfg(test)]
mod tests;
