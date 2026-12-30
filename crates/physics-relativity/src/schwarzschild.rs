//! Autour d'un astre rond sans rotation (métrique de Schwarzschild), de paramètre
//! `mu = G M` (m³/s²) : horloges, orbites et rayons de lumière.
//!
//! Les trajectoires sont données en `u = 1/r` selon l'angle `φ` :
//! `u'' + u = GM/l² + 3 GM u²/c²` pour un corps de moment cinétique `l` par
//! unité de masse, sans le premier terme du second membre pour la lumière
//! (D. Tong, *General Relativity*, § 1.3, éq. (1.54) pour la lumière).

use std::f64::consts::PI;

use crate::C;

/// Rayon de Schwarzschild `2 GM/c²`, m : l'horizon d'un trou noir.
pub fn horizon(mu: f64) -> f64 {
    2.0 * mu / (C * C)
}

/// Temps marqué par une horloge immobile au rayon `r`, par seconde d'une horloge
/// très lointaine : `√(1 − r_s/r)`. Demande `r` au-delà de l'horizon.
pub fn clock_rate(mu: f64, r: f64) -> f64 {
    (1.0 - horizon(mu) / r).sqrt()
}

/// De même pour une horloge sur une orbite circulaire de rayon `r > 1,5 r_s` :
/// `√(1 − 3 GM/(r c²))`, gravitation et vitesse ensemble.
pub fn orbiting_clock_rate(mu: f64, r: f64) -> f64 {
    (1.0 - 1.5 * horizon(mu) / r).sqrt()
}

/// Avance du périhélie par tour (rad) en champ faible :
/// `6π GM / (c² a (1 − e²))` (Will 2014, éq. (64) avec `γ = β = 1`).
pub fn perihelion_advance(mu: f64, semi_major: f64, eccentricity: f64) -> f64 {
    6.0 * PI * mu / (C * C * semi_major * (1.0 - eccentricity * eccentricity))
}

/// Déviation d'un rayon passant à la distance `b`, en champ faible (rad) :
/// `4 GM/(c² b)` (Will 2014, éq. (59) et (60)).
pub fn weak_deflection(mu: f64, b: f64) -> f64 {
    4.0 * mu / (C * C * b)
}

/// Paramètre d'impact `√27 GM/c²` sous lequel la lumière tombe dans le trou.
pub fn capture_impact(mu: f64) -> f64 {
    27.0_f64.sqrt() * mu / (C * C)
}

/// Retard d'un écho radar passant près de l'astre (s), aller et retour, entre
/// deux points aux distances `near` et `far`, le rayon passant à `b` de l'astre
/// (Will 2014, éq. (62) avec `γ = 1`, points de part et d'autre, `b` petit).
pub fn shapiro_delay(mu: f64, near: f64, far: f64, b: f64) -> f64 {
    4.0 * mu / (C * C * C) * (4.0 * near * far / (b * b)).ln()
}

/// Trajectoire en cours : `u = 1/r` et sa dérivée selon l'angle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Path {
    /// `1/r`, m⁻¹.
    pub u: f64,
    /// `du/dφ`, m⁻¹.
    pub slope: f64,
    /// Angle parcouru, rad.
    pub angle: f64,
    /// Terme constant `GM/l²`, nul pour la lumière.
    source: f64,
    /// `3 GM/c²`.
    bend: f64,
}

impl Path {
    /// Corps au point le plus proche (`r = near`) d'une orbite qui, chez Newton,
    /// aurait l'excentricité `e` : `l² = GM near (1 + e)`.
    pub fn orbit(mu: f64, near: f64, eccentricity: f64) -> Self {
        Self {
            u: 1.0 / near,
            slope: 0.0,
            angle: 0.0,
            source: 1.0 / (near * (1.0 + eccentricity)),
            bend: 3.0 * mu / (C * C),
        }
    }

    /// Rayon de lumière venant de très loin avec le paramètre d'impact `b` :
    /// `u = 0` et `du/dφ = 1/b`.
    pub fn light(mu: f64, b: f64) -> Self {
        Self {
            u: 0.0,
            slope: 1.0 / b,
            angle: 0.0,
            source: 0.0,
            bend: 3.0 * mu / (C * C),
        }
    }

    /// Avance de `step` radians (Runge-Kutta d'ordre 4).
    pub fn advance(&mut self, step: f64) {
        let pull = |u: f64| self.source + self.bend * u * u - u;
        let (u, s) = (self.u, self.slope);
        let (k1, l1) = (s, pull(u));
        let (k2, l2) = (s + 0.5 * step * l1, pull(u + 0.5 * step * k1));
        let (k3, l3) = (s + 0.5 * step * l2, pull(u + 0.5 * step * k2));
        let (k4, l4) = (s + step * l3, pull(u + step * k3));
        self.u += step / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        self.slope += step / 6.0 * (l1 + 2.0 * l2 + 2.0 * l3 + l4);
        self.angle += step;
    }

    /// Rayon `1/u` (m), tant que le corps n'est pas parti à l'infini.
    pub fn radius(&self) -> Option<f64> {
        (self.u > 0.0).then(|| 1.0 / self.u)
    }

    /// Avance jusqu'à ce que `value` s'annule et rend l'angle atteint, ou `None`
    /// après `turns` tours. Dernier pas raccourci par interpolation.
    fn until(&mut self, step: f64, turns: f64, value: impl Fn(&Self) -> f64) -> Option<f64> {
        while self.angle < turns * 2.0 * PI {
            let before = *self;
            self.advance(step);
            let (a, b) = (value(&before), value(self));
            if a > 0.0 && b <= 0.0 {
                return Some(before.angle + step * a / (a - b));
            }
        }
        None
    }
}

/// Angle entre deux passages au plus près, moins un tour (rad), calculé pas à
/// pas. `None` si le corps tombe ou s'échappe.
pub fn measured_advance(mu: f64, near: f64, eccentricity: f64, steps_per_turn: u32) -> Option<f64> {
    let mut path = Path::orbit(mu, near, eccentricity);
    let step = 2.0 * PI / f64::from(steps_per_turn);
    // `slope` redescend à zéro au plus près : u y est maximal.
    path.until(step, 0.75, |p| -p.slope)?;
    let next = path.until(step, 2.0, |p| p.slope)?;
    Some(next - 2.0 * PI)
}

/// Déviation d'un rayon de paramètre d'impact `b` (rad), calculée pas à pas.
/// `None` si la lumière est capturée.
pub fn measured_deflection(mu: f64, b: f64, steps_per_turn: u32) -> Option<f64> {
    if b <= capture_impact(mu) {
        return None;
    }
    let mut path = Path::light(mu, b);
    let step = 2.0 * PI / f64::from(steps_per_turn);
    let out = path.until(step, 8.0, |p| p.u)?;
    Some(out - PI)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `GM` du Soleil (JPL DE440) et son rayon.
    const SUN: f64 = 1.327_124_400_412_794e20;
    const SUN_RADIUS: f64 = 6.96e8;
    const ARCSEC: f64 = PI / 648_000.0;

    #[test]
    fn mercury_advances_by_43_arcseconds_per_century() {
        let (a, e) = (5.7909e10, 0.2056);
        let turns_per_century = 36_525.0 / 87.969;
        let seconds = perihelion_advance(SUN, a, e) * turns_per_century / ARCSEC;
        // Will 2014, éq. (65) : 42,98" par siècle.
        assert!((seconds - 42.98).abs() < 0.02, "{seconds}");
    }

    #[test]
    fn the_sun_bends_a_grazing_ray_by_1_75_arcseconds() {
        let seconds = weak_deflection(SUN, SUN_RADIUS) / ARCSEC;
        assert!((seconds - 1.75).abs() < 0.002, "{seconds}");
    }

    /// Les trajectoires calculées rejoignent les formules de champ faible, à un
    /// terme d'ordre `GM/(c² r)` près.
    #[test]
    fn integrated_paths_match_the_weak_field_formulas() {
        let mu = 1e26;
        let unit = mu / (C * C);
        let (near, e) = (2000.0 * unit, 0.3);
        let measured = measured_advance(mu, near, e, 2000).expect("orbite liée");
        let formula = perihelion_advance(mu, near / (1.0 - e), e);
        assert!(
            (measured / formula - 1.0).abs() < 3e-3,
            "{measured} {formula}"
        );

        let b = 1000.0 * unit;
        let measured = measured_deflection(mu, b, 4000).expect("rayon qui passe");
        // Le terme suivant, du second ordre, vaut environ 3 GM/(c² b) du premier.
        let ratio = measured / weak_deflection(mu, b);
        assert!((ratio - 1.0).abs() < 4e-3, "{ratio}");
    }

    #[test]
    fn light_aimed_too_close_is_captured() {
        let mu = 1e26;
        let limit = capture_impact(mu);
        assert_eq!(measured_deflection(mu, 0.999 * limit, 1000), None);
        let mut falling = Path::light(mu, 0.999 * limit);
        let crossed = (0..4000).any(|_| {
            falling.advance(0.005);
            falling.radius().is_some_and(|r| r < horizon(mu))
        });
        assert!(crossed);
        // Juste au-dessus, la lumière fait plus d'un quart de tour de détour.
        let grazing = measured_deflection(mu, 1.001 * limit, 4000).expect("passe");
        assert!(grazing > PI, "{grazing}");
    }

    /// Horloges de GPS (Ashby 2003 : `GM`, rayon d'orbite et `Φ₀/c²` du géoïde).
    #[test]
    fn a_gps_clock_gains_38_microseconds_a_day() {
        let (mu, orbit) = (3.986_004_418e14, 2.656_175e7);
        let ground = 1.0 - 6.969_290_134e-10;
        let gain = (orbiting_clock_rate(mu, orbit) - ground) * 86_400.0 * 1e6;
        assert!((gain - 38.57).abs() < 0.02, "{gain}");
    }

    #[test]
    fn clocks_stop_at_the_horizon() {
        assert_eq!(clock_rate(SUN, horizon(SUN)), 0.0);
        assert!((horizon(SUN) - 2953.0).abs() < 1.0);
        assert!(orbiting_clock_rate(SUN, 1e9) < clock_rate(SUN, 1e9));
    }

    /// Ordre de grandeur cité par Will (éq. (63)) : environ 250 µs pour Mars.
    #[test]
    fn the_radar_echo_from_mars_is_late() {
        let micro = 1e6 * shapiro_delay(SUN, 1.496e11, 2.279e11, SUN_RADIUS);
        assert!((240.0..255.0).contains(&micro), "{micro}");
    }
}
