//! Milieu de propagation.

use crate::WaveError;

/// Vitesse de la lumière dans le vide, en m/s (exacte par définition du mètre).
pub const LIGHT_SPEED: f64 = 299_792_458.0;

/// Milieu : inertie `a` et raideur `b` de `a ∂²u/∂t² = ∇·(b ∇u)`. Les unités
/// dépendent de `u` ; `b / a` est toujours en m²/s².
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Medium {
    inertia: f64,
    stiffness: f64,
}

impl Medium {
    /// Milieu quelconque ; `a` et `b` strictement positifs. Corde tendue :
    /// masse linéique (kg/m) et tension (N), `u` étant le déplacement (m).
    pub fn new(inertia: f64, stiffness: f64) -> Result<Self, WaveError> {
        let valid = |x: f64| x.is_finite() && x > 0.0;
        let speed_squared = stiffness / inertia;
        if !(valid(inertia) && valid(stiffness) && valid(speed_squared)) {
            return Err(WaveError::InvalidMedium(
                "inertie et raideur strictement positives et finies",
            ));
        }
        Ok(Self { inertia, stiffness })
    }

    /// Son dans un fluide au repos : `u` est la surpression (Pa), `density` en
    /// kg/m³, `speed` en m/s. `a = 1 / (ρ c²)`, `b = 1 / ρ`.
    pub fn acoustic(density: f64, speed: f64) -> Result<Self, WaveError> {
        Self::new(1.0 / (density * speed * speed), 1.0 / density)
    }

    /// Onde électromagnétique dont le champ électrique garde une direction
    /// perpendiculaire au plan de calcul (1D ou 2D) : `u` est cette composante
    /// (V/m). Permittivité et perméabilité relatives. `a = εr / c²`, `b = 1 / μr`.
    pub fn electromagnetic(permittivity: f64, permeability: f64) -> Result<Self, WaveError> {
        Self::new(
            permittivity / (LIGHT_SPEED * LIGHT_SPEED),
            1.0 / permeability,
        )
    }

    /// Vagues longues et peu hautes (1D ou 2D horizontal) : `u` est l'élévation
    /// de la surface (m), `gravity` en m/s², `depth` en m. `a = 1`, `b = g H`.
    /// Faux dès que la longueur d'onde n'est plus grande devant la profondeur.
    pub fn shallow_water(gravity: f64, depth: f64) -> Result<Self, WaveError> {
        if !(gravity > 0.0 && depth > 0.0) {
            return Err(WaveError::InvalidMedium(
                "pesanteur et profondeur strictement positives",
            ));
        }
        Self::new(1.0, gravity * depth)
    }

    /// Inertie `a`.
    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    /// Raideur `b`.
    pub fn stiffness(&self) -> f64 {
        self.stiffness
    }

    /// Vitesse de propagation `√(b / a)`, en m/s.
    pub fn speed(&self) -> f64 {
        (self.stiffness / self.inertia).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_kind_of_wave_has_its_known_speed() {
        let close = |m: Medium, c: f64| assert!((m.speed() / c - 1.0).abs() < 1e-14);
        close(Medium::acoustic(1.2, 340.0).unwrap(), 340.0);
        // Indice 1,5 : εr = 2,25.
        close(
            Medium::electromagnetic(2.25, 1.0).unwrap(),
            LIGHT_SPEED / 1.5,
        );
        close(Medium::shallow_water(10.0, 40.0).unwrap(), 20.0);
        close(Medium::new(0.01, 100.0).unwrap(), 100.0);
    }

    #[test]
    fn invalid_media_are_refused() {
        assert!(Medium::new(0.0, 1.0).is_err());
        assert!(Medium::new(1.0, f64::NAN).is_err());
        assert!(Medium::acoustic(-1.0, 340.0).is_err());
        assert!(Medium::acoustic(1.0, 0.0).is_err());
        assert!(Medium::electromagnetic(1.0, -1.0).is_err());
        assert!(Medium::shallow_water(-10.0, -4.0).is_err());
    }
}
