//! Propriété d'un matériau en fonction de la température : table interpolée.

use std::sync::Arc;

use crate::DeformableError;

/// Courbe `T ↦ valeur` définie par des points `(T en K, valeur)` à températures
/// strictement croissantes. **Interpolation linéaire** entre les points,
/// **valeur constante** (celle du premier ou du dernier point) en dehors de la
/// table : choix de modélisation, pas une extrapolation physique.
#[derive(Debug, Clone, PartialEq)]
pub struct Curve {
    points: Arc<[(f64, f64)]>,
}

impl Curve {
    /// Au moins un point ; températures finies, `> 0` et strictement croissantes ;
    /// valeurs finies.
    pub fn new(points: Vec<(f64, f64)>) -> Result<Self, DeformableError> {
        let valid = !points.is_empty()
            && points
                .iter()
                .all(|(t, v)| t.is_finite() && *t > 0.0 && v.is_finite())
            && points.windows(2).all(|w| w[0].0 < w[1].0);
        if !valid {
            return Err(DeformableError::InvalidMaterial(
                "courbe : au moins un point, températures (K) > 0 strictement croissantes, valeurs finies",
            ));
        }
        Ok(Self {
            points: points.into(),
        })
    }

    /// Courbe qui impose la même valeur à toute température.
    pub fn constant(value: f64) -> Result<Self, DeformableError> {
        Self::new(vec![(1.0, value)])
    }

    /// Vrai si toutes les valeurs de la table sont strictement positives (la courbe,
    /// affine par morceaux et constante au-delà, l'est alors partout).
    pub fn positive(&self) -> bool {
        self.points.iter().all(|p| p.1 > 0.0)
    }

    /// Valeur à la température `t` (K).
    pub fn value(&self, t: f64) -> f64 {
        let p = &self.points;
        if t <= p[0].0 {
            return p[0].1;
        }
        let last = p[p.len() - 1];
        if t >= last.0 {
            return last.1;
        }
        let upper = p.partition_point(|point| point.0 <= t);
        let (a, b) = (p[upper - 1], p[upper]);
        a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0)
    }

    /// Intégrale `∫_a^b f(θ) dθ` (exacte : la courbe est affine par morceaux). Signée
    /// si `b < a`.
    pub fn integral(&self, a: f64, b: f64) -> f64 {
        if b < a {
            return -self.integral(b, a);
        }
        let p = &self.points;
        // Bornes de la table : valeur constante hors de `[p₀, p_n]`.
        let (first, last) = (p[0], p[p.len() - 1]);
        let mut total = 0.0;
        let outside_low = (b.min(first.0) - a.min(first.0)).max(0.0);
        total += outside_low * first.1;
        let outside_high = (b.max(last.0) - a.max(last.0)).max(0.0);
        total += outside_high * last.1;
        let (lo, hi) = (a.max(first.0), b.min(last.0));
        if lo < hi {
            // Points de coupure : `lo`, les points de la table dans `]lo, hi[`, `hi`.
            let mut knots = vec![lo];
            knots.extend(p.iter().map(|point| point.0).filter(|t| *t > lo && *t < hi));
            knots.push(hi);
            for w in knots.windows(2) {
                total += 0.5 * (self.value(w[0]) + self.value(w[1])) * (w[1] - w[0]);
            }
        }
        total
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve() -> Curve {
        Curve::new(vec![(300.0, 1.0), (400.0, 3.0), (600.0, 3.0)]).unwrap()
    }

    #[test]
    fn it_interpolates_linearly_and_stays_constant_outside() {
        let c = curve();
        assert_eq!(c.value(200.0), 1.0);
        assert_eq!(c.value(300.0), 1.0);
        assert!((c.value(350.0) - 2.0).abs() < 1e-15);
        assert_eq!(c.value(500.0), 3.0);
        assert_eq!(c.value(900.0), 3.0);
    }

    #[test]
    fn its_integral_is_exact() {
        let c = curve();
        // 300 → 400 : trapèze moyen 2 × 100 ; 400 → 600 : 3 × 200.
        assert!((c.integral(300.0, 600.0) - 800.0).abs() < 1e-12);
        // Hors table : constantes. 200 → 300 : 1 × 100 ; 600 → 700 : 3 × 100.
        assert!((c.integral(200.0, 700.0) - (100.0 + 800.0 + 300.0)).abs() < 1e-12);
        // Intervalle dans un segment : de 300 à 350, moyenne (1 + 2) / 2.
        assert!((c.integral(300.0, 350.0) - 75.0).abs() < 1e-12);
        // Signée, et additive.
        assert!((c.integral(700.0, 200.0) + 1200.0).abs() < 1e-12);
        let split = c.integral(250.0, 380.0) + c.integral(380.0, 650.0);
        assert!((split - c.integral(250.0, 650.0)).abs() < 1e-12);
    }

    #[test]
    fn invalid_curves_are_refused() {
        assert!(Curve::new(vec![]).is_err());
        assert!(Curve::new(vec![(300.0, 1.0), (300.0, 2.0)]).is_err());
        assert!(Curve::new(vec![(400.0, 1.0), (300.0, 2.0)]).is_err());
        assert!(Curve::new(vec![(0.0, 1.0)]).is_err());
        assert!(Curve::new(vec![(300.0, f64::NAN)]).is_err());
    }
}
