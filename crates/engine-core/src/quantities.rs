//! Grandeurs physiques partagées par les domaines, en unités SI.
//!
//! Chaque grandeur est un type distinct et seules les opérations écrites ici
//! existent. Un domaine déclare ses propres grandeurs de la même façon.
//!
//! ```
//! use engine_core::DVec3;
//! use engine_core::quantities::{Acceleration, Force, Mass};
//!
//! let force: Force = Mass(2.0) * Acceleration(DVec3::X);
//! assert_eq!(force, Force(DVec3::new(2.0, 0.0, 0.0)));
//! ```
//!
//! Additionner des grandeurs différentes ne compile pas :
//!
//! ```compile_fail,E0308
//! use engine_core::DVec3;
//! use engine_core::quantities::{Force, Velocity};
//!
//! let _ = Force(DVec3::X) + Velocity(DVec3::X);
//! ```

use std::iter::Sum;
use std::ops::{Add, Div, Mul, Sub};

use glam::DVec3;

/// Masse en kg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mass(pub f64);

/// Durée ou instant simulé en s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Time(pub f64);

/// Énergie en J.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Energy(pub f64);

/// Position en m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Position(pub DVec3);

/// Déplacement, ou écart entre deux positions, en m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Displacement(pub DVec3);

/// Vitesse en m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Velocity(pub DVec3);

/// Accélération en m/s².
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Acceleration(pub DVec3);

/// Force en N.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Force(pub DVec3);

impl Add for Mass {
    type Output = Mass;
    fn add(self, other: Mass) -> Mass {
        Mass(self.0 + other.0)
    }
}

impl Add for Energy {
    type Output = Energy;
    fn add(self, other: Energy) -> Energy {
        Energy(self.0 + other.0)
    }
}

impl Sub for Position {
    type Output = Displacement;
    fn sub(self, other: Position) -> Displacement {
        Displacement(self.0 - other.0)
    }
}

impl Add<Displacement> for Position {
    type Output = Position;
    fn add(self, displacement: Displacement) -> Position {
        Position(self.0 + displacement.0)
    }
}

impl Add for Acceleration {
    type Output = Acceleration;
    fn add(self, other: Acceleration) -> Acceleration {
        Acceleration(self.0 + other.0)
    }
}

impl Add for Velocity {
    type Output = Velocity;
    fn add(self, other: Velocity) -> Velocity {
        Velocity(self.0 + other.0)
    }
}

impl Mul<Time> for Velocity {
    type Output = Displacement;
    fn mul(self, time: Time) -> Displacement {
        Displacement(self.0 * time.0)
    }
}

impl Mul<Time> for Acceleration {
    type Output = Velocity;
    fn mul(self, time: Time) -> Velocity {
        Velocity(self.0 * time.0)
    }
}

impl Mul<Acceleration> for Mass {
    type Output = Force;
    fn mul(self, acceleration: Acceleration) -> Force {
        Force(acceleration.0 * self.0)
    }
}

impl Div<Mass> for Force {
    type Output = Acceleration;
    fn div(self, mass: Mass) -> Acceleration {
        Acceleration(self.0 / mass.0)
    }
}

/// Les forces qui agissent ensemble s'additionnent.
impl Sum for Force {
    fn sum<I: Iterator<Item = Force>>(forces: I) -> Force {
        Force(forces.fold(DVec3::ZERO, |total, force| total + force.0))
    }
}
