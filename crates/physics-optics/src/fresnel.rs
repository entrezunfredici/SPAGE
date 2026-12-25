//! Réflexion et réfraction à une surface lisse.

use engine_core::DVec3;

/// Nombre complexe, juste ce qu'il faut pour les équations de Fresnel.
#[derive(Clone, Copy)]
struct Complex(f64, f64);

impl Complex {
    /// Racine de partie réelle positive ; imaginaire pure positive si le nombre
    /// est réel négatif.
    fn sqrt(self) -> Self {
        let modulus = self.0.hypot(self.1);
        let re = (0.5 * (modulus + self.0)).max(0.0).sqrt();
        let im = (0.5 * (modulus - self.0)).max(0.0).sqrt();
        Self(re, im.copysign(self.1))
    }

    fn scale(self, factor: f64) -> Self {
        Self(self.0 * factor, self.1 * factor)
    }

    /// `|(a − b) / (a + b)|²`.
    fn contrast(a: Self, b: Self) -> f64 {
        let square = |x: f64, y: f64| x * x + y * y;
        square(a.0 - b.0, a.1 - b.1) / square(a.0 + b.0, a.1 + b.1)
    }
}

/// Parts réfléchies `(Rs, Rp)` de la puissance, pour les polarisations
/// perpendiculaire et parallèle au plan d'incidence. `cosine` : cosinus de l'angle
/// d'incidence (`]0, 1]`) ; `from` : indice du milieu d'arrivée ; `index` et
/// `extinction` : indice complexe `n + i k` de l'autre côté (`k = 0` pour un milieu
/// transparent). Vaut `(1, 1)` en réflexion totale.
pub fn reflectance(cosine: f64, from: f64, index: f64, extinction: f64) -> (f64, f64) {
    let square = Complex(
        index * index - extinction * extinction,
        2.0 * index * extinction,
    );
    let tangential = from * from * (1.0 - cosine * cosine);
    // N₂ cos θ₂.
    let through = Complex(square.0 - tangential, square.1).sqrt();
    (
        Complex::contrast(Complex(from * cosine, 0.0), through),
        Complex::contrast(square.scale(cosine), through.scale(from)),
    )
}

/// Extinction d'un métal d'indice `n = 1` qui réfléchit la part `reflectance` de la
/// lumière reçue de face dans le vide : `k = 2 √(R / (1 − R))`. Pour un métal dont on
/// ne connaît que `R`, limité à 0,999.
pub fn normal_extinction(reflectance: f64) -> f64 {
    let share = reflectance.clamp(0.0, 0.999);
    2.0 * (share / (1.0 - share)).sqrt()
}

/// Direction réfléchie ; `normal` unitaire, du côté d'où vient le rayon.
pub(crate) fn reflect(direction: DVec3, normal: DVec3) -> DVec3 {
    (direction - 2.0 * direction.dot(normal) * normal).normalize()
}

/// Direction réfractée (Snell-Descartes), ou `None` en réflexion totale.
pub(crate) fn refract(direction: DVec3, normal: DVec3, from: f64, to: f64) -> Option<DVec3> {
    let ratio = from / to;
    let cosine = -direction.dot(normal);
    let square = 1.0 - ratio * ratio * (1.0 - cosine * cosine);
    (square > 0.0)
        .then(|| (ratio * direction + (ratio * cosine - square.sqrt()) * normal).normalize())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glass_reflects_four_percent_and_nothing_at_brewster_angle() {
        let (s, p) = reflectance(1.0, 1.0, 1.5, 0.0);
        assert!((s - 0.04).abs() < 1e-15 && (p - 0.04).abs() < 1e-15);
        let (s, p) = reflectance(1.5f64.atan().cos(), 1.0, 1.5, 0.0);
        // Rs = ((n² − 1)/(n² + 1))² à cet angle.
        assert!(p < 1e-30 && (s - (1.25f64 / 3.25).powi(2)).abs() < 1e-14);
    }

    #[test]
    fn reflection_is_total_beyond_the_critical_angle_only() {
        let critical = (1.0f64 / 1.5).asin();
        let normal = DVec3::Z;
        for (angle, total) in [(critical - 1e-3, false), (critical + 1e-3, true)] {
            let (s, p) = reflectance(angle.cos(), 1.5, 1.0, 0.0);
            let direction = DVec3::new(angle.sin(), 0.0, -angle.cos());
            assert_eq!(s == 1.0 && p == 1.0, total);
            assert_eq!(refract(direction, normal, 1.5, 1.0).is_none(), total);
        }
    }

    #[test]
    fn a_metal_at_normal_incidence_follows_the_closed_formula() {
        let (n, k) = (0.055, 3.32);
        let expected = ((n - 1.0f64).powi(2) + k * k) / ((n + 1.0f64).powi(2) + k * k);
        let (s, p) = reflectance(1.0, 1.0, n, k);
        assert!((s - expected).abs() < 1e-14 && (p - expected).abs() < 1e-14);
    }

    #[test]
    fn a_ray_and_its_reverse_share_the_same_reflectance() {
        let (inside, outside) = (0.4f64, (1.5 * 0.4f64.sin()).asin());
        let there = reflectance(outside.cos(), 1.0, 1.5, 0.0);
        let back = reflectance(inside.cos(), 1.5, 1.0, 0.0);
        assert!((there.0 - back.0).abs() < 1e-14 && (there.1 - back.1).abs() < 1e-14);
    }
}
