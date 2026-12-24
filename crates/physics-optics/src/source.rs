//! Sources de lumière qui envoient une puissance donnée.

use std::f64::consts::{PI, TAU};

use engine_core::DVec3;

use crate::{OpticsError, Spectrum, blackbody_exitance, random::Random};

/// D'où et vers où part la lumière.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Emitter {
    /// Point qui émet autant dans toutes les directions.
    Point(DVec3),
    /// Faisceau parallèle uniforme : centre du disque de départ, direction, rayon
    /// du disque (m, peut être nul).
    Beam {
        /// Centre du disque de départ.
        origin: DVec3,
        /// Direction du faisceau.
        direction: DVec3,
        /// Rayon du disque.
        radius: f64,
    },
    /// Surface d'une sphère, selon la loi de Lambert (même éclat sous tous les
    /// angles) : soleil, filament, lampe à globe.
    Sphere {
        /// Centre.
        center: DVec3,
        /// Rayon.
        radius: f64,
    },
}

/// Source : géométrie, puissance (W) et spectre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Source {
    emitter: Emitter,
    power: f64,
    spectrum: Spectrum,
}

impl Source {
    /// Puissance strictement positive, direction non nulle, rayons positifs (celui
    /// d'une sphère strictement).
    pub fn new(emitter: Emitter, power: f64, spectrum: Spectrum) -> Result<Self, OpticsError> {
        let valid = match emitter {
            Emitter::Point(at) => at.is_finite(),
            Emitter::Beam {
                origin,
                direction,
                radius,
            } => {
                origin.is_finite()
                    && direction.try_normalize().is_some()
                    && radius.is_finite()
                    && radius >= 0.0
            }
            Emitter::Sphere { center, radius } => {
                center.is_finite() && radius.is_finite() && radius > 0.0
            }
        };
        if !(valid && power.is_finite() && power > 0.0 && spectrum.is_valid()) {
            return Err(OpticsError::InvalidInput("source"));
        }
        Ok(Self {
            emitter,
            power,
            spectrum,
        })
    }

    /// Sphère chauffée à `temperature` (K), qui émet la part `emissivity`
    /// (`]0, 1]`) du corps noir : `ε σ T⁴` par m².
    pub fn hot_sphere(
        center: DVec3,
        radius: f64,
        temperature: f64,
        emissivity: f64,
    ) -> Result<Self, OpticsError> {
        if !(emissivity > 0.0 && emissivity <= 1.0) {
            return Err(OpticsError::InvalidInput("émissivité entre 0 et 1"));
        }
        let power = emissivity * blackbody_exitance(temperature) * 4.0 * PI * radius * radius;
        Self::new(
            Emitter::Sphere { center, radius },
            power,
            Spectrum::Blackbody(temperature),
        )
    }

    /// Puissance émise, en W.
    pub fn power(&self) -> f64 {
        self.power
    }

    /// Départ, direction et longueur d'onde d'un paquet.
    pub(crate) fn emit(&self, random: &mut Random) -> (DVec3, DVec3, f64) {
        let wavelength = self.spectrum.sample(random);
        let (origin, direction) = match self.emitter {
            Emitter::Point(at) => (at, random.direction()),
            Emitter::Beam {
                origin,
                direction,
                radius,
            } => {
                let direction = direction.normalize();
                let side = direction.any_orthonormal_vector();
                let r = radius * random.uniform().sqrt();
                let (sin, cos) = (TAU * random.uniform()).sin_cos();
                (
                    origin + r * (cos * side + sin * direction.cross(side)),
                    direction,
                )
            }
            Emitter::Sphere { center, radius } => {
                let normal = random.direction();
                (center + radius * normal, random.lambert(normal))
            }
        };
        (origin, direction, wavelength)
    }
}
