//! Métal dépoli : miroirs microscopiques inclinés au hasard (Trowbridge-Reitz, dit
//! GGX), avec masquage entre facettes. Voir la fiche « Lumière ».

use std::f64::consts::{PI, TAU};

use engine_core::{DQuat, DVec3};

use crate::{
    OpticsError,
    fresnel::{reflect, reflectance},
    random::Random,
};

/// État de surface d'un métal : pente typique des facettes, sans unité, le long du
/// brossage et en travers. Nul des deux côtés : miroir. Le brossage suit l'axe `x` du
/// corps, ou son axe `z` sur les faces perpendiculaires à `x`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Finish {
    along: f64,
    across: f64,
}

impl Finish {
    /// Miroir.
    pub const POLISHED: Self = Self {
        along: 0.0,
        across: 0.0,
    };

    /// Surface satinée, pareille dans toutes les directions ; `slope` dans
    /// `[0,001, 1]`.
    pub fn satin(slope: f64) -> Result<Self, OpticsError> {
        Self::brushed(slope, slope)
    }

    /// Surface brossée : pentes `along` le long des stries et `across` en travers,
    /// dans `[0,001, 1]`.
    pub fn brushed(along: f64, across: f64) -> Result<Self, OpticsError> {
        if [along, across].iter().all(|s| (1e-3..=1.0).contains(s)) {
            Ok(Self { along, across })
        } else {
            Err(OpticsError::InvalidProperty("pente entre 0,001 et 1"))
        }
    }

    /// Pentes `(le long, en travers)` ; nulles pour un miroir.
    pub fn slopes(&self) -> (f64, f64) {
        (self.along, self.across)
    }
}

/// Point d'une surface dépolie vu depuis une direction.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Facets {
    /// Le long du brossage, en travers, normale.
    axes: [DVec3; 3],
    finish: Finish,
    /// Vers l'observateur, dans ces axes.
    viewer: DVec3,
    /// Indice du milieu, puis indice complexe du métal.
    optics: (f64, f64, f64),
}

impl Facets {
    pub(crate) fn new(
        direction: DVec3,
        normal: DVec3,
        orientation: DQuat,
        finish: Finish,
        optics: (f64, f64, f64),
    ) -> Self {
        let flat = |axis: DVec3| axis - axis.dot(normal) * normal;
        let mut along = flat(orientation * DVec3::X);
        if along.length_squared() < 0.01 {
            along = flat(orientation * DVec3::Z);
        }
        let along = along.normalize();
        let axes = [along, normal.cross(along), normal];
        let mut viewer = DVec3::from_array(axes.map(|axis| -direction.dot(axis)));
        // Vue rasante : évite une division par zéro.
        viewer.z = viewer.z.max(1e-9);
        Self {
            axes,
            finish,
            viewer,
            optics,
        }
    }

    /// `Λ` : facettes cachées par facette visible, vue de `w`.
    fn hidden(&self, w: DVec3) -> f64 {
        let Finish { along, across } = self.finish;
        let slope = ((along * w.x).powi(2) + (across * w.y).powi(2)) / (w.z * w.z);
        0.5 * ((1.0 + slope).sqrt() - 1.0)
    }

    /// Densité des facettes de normale `m`.
    fn density_of(&self, m: DVec3) -> f64 {
        let Finish { along, across } = self.finish;
        let square = (m.x / along).powi(2) + (m.y / across).powi(2) + m.z * m.z;
        1.0 / (PI * along * across * square * square)
    }

    fn mirror(&self, m: DVec3) -> f64 {
        let (from, index, extinction) = self.optics;
        let cosine = self.viewer.dot(m).clamp(0.0, 1.0);
        let (s, p) = reflectance(cosine, from, index, extinction);
        0.5 * (s + p)
    }

    /// Direction renvoyée, tirée parmi les facettes visibles, et probabilité d'être
    /// renvoyé ainsi. `None` : le rayon repart vers la surface, il est perdu.
    pub(crate) fn scatter(&self, random: &mut Random) -> Option<(DVec3, f64)> {
        let Finish { along, across } = self.finish;
        let v = self.viewer;
        // Surface étirée en demi-sphère, dont on tire un point vu de `v`.
        let up = DVec3::new(along * v.x, across * v.y, v.z).normalize();
        let first = DVec3::Z.cross(up).try_normalize().unwrap_or(DVec3::X);
        let second = up.cross(first);
        let radius = random.uniform().sqrt();
        let (sin, cos) = (TAU * random.uniform()).sin_cos();
        let x = radius * cos;
        let edge = (1.0 - x * x).sqrt();
        let y = edge + 0.5 * (1.0 + up.z) * (radius * sin - edge);
        let z = (1.0 - x * x - y * y).max(0.0).sqrt();
        let m = x * first + y * second + z * up;
        let m = DVec3::new(along * m.x, across * m.y, m.z.max(1e-9)).normalize();
        let out = reflect(-v, m);
        if out.z <= 0.0 {
            return None;
        }
        // Part non masquée à la sortie, sachant que la facette est visible.
        let seen = 1.0 + self.hidden(v);
        let chance = self.mirror(m) * seen / (seen + self.hidden(out));
        let [along, across, normal] = self.axes;
        let world = out.x * along + out.y * across + out.z * normal;
        Some((world.normalize(), chance))
    }

    /// Vers `toward` : part renvoyée par stéradian, cosinus compris, et densité avec
    /// laquelle [`Self::scatter`] tire cette direction.
    pub(crate) fn toward(&self, toward: DVec3) -> (f64, f64) {
        let v = self.viewer;
        let w = DVec3::from_array(self.axes.map(|axis| toward.dot(axis)));
        if w.z <= 0.0 {
            return (0.0, 0.0);
        }
        let m = (v + w).normalize();
        let facets = self.density_of(m) / (4.0 * v.z);
        let seen = 1.0 + self.hidden(v);
        (
            facets * self.mirror(m) / (seen + self.hidden(w)),
            facets / seen,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn facets(direction: DVec3, along: f64, across: f64) -> Facets {
        let finish = Finish::brushed(along, across).unwrap();
        Facets::new(
            direction.normalize(),
            DVec3::Z,
            DQuat::IDENTITY,
            finish,
            (1.0, 0.2, 3.5),
        )
    }

    /// Intégrale sur la demi-sphère, en `(cos θ, φ)`, par points milieux.
    fn integral(f: impl Fn(DVec3) -> f64) -> f64 {
        let (rows, columns) = (600, 1200);
        let mut sum = 0.0;
        for i in 0..rows {
            let z = (i as f64 + 0.5) / rows as f64;
            let r = (1.0 - z * z).sqrt();
            for j in 0..columns {
                let (sin, cos) = (TAU * (j as f64 + 0.5) / columns as f64).sin_cos();
                sum += f(DVec3::new(r * cos, r * sin, z));
            }
        }
        sum * TAU / (rows * columns) as f64
    }

    #[test]
    fn drawn_directions_follow_the_announced_law() {
        for (direction, along, across) in [
            (DVec3::new(0.3, 0.0, -1.0), 0.3, 0.3),
            (DVec3::new(1.0, 0.5, -0.6), 0.2, 0.5),
        ] {
            let surface = facets(direction, along, across);
            let draws = 200_000;
            let mut random = Random::new(4, 0);
            let mut sums = [0.0; 3];
            for _ in 0..draws {
                if let Some((out, chance)) = surface.scatter(&mut random) {
                    assert!((0.0..=1.0).contains(&chance));
                    // Part renvoyée, part tirée au-dessus, moment non symétrique.
                    for (sum, value) in sums.iter_mut().zip([chance, 1.0, chance * out.x]) {
                        *sum += value;
                    }
                }
            }
            let expected = [
                integral(|w| surface.toward(w).0),
                integral(|w| surface.toward(w).1),
                integral(|w| surface.toward(w).0 * w.x),
            ];
            for (sum, expected) in sums.iter().zip(expected) {
                let found = sum / f64::from(draws);
                println!("{found:.4} (théorie {expected:.4})");
                // Écart type au plus 1/2 par tirage : 5 σ = 0,0056.
                assert!((found - expected).abs() < 0.0056);
            }
        }
    }

    #[test]
    fn light_may_travel_either_way() {
        let (a, b) = (
            DVec3::new(0.5, 0.2, 0.7).normalize(),
            DVec3::new(-0.1, 0.6, 0.4).normalize(),
        );
        let there = facets(-a, 0.15, 0.4).toward(b).0 / b.z;
        let back = facets(-b, 0.15, 0.4).toward(a).0 / a.z;
        assert!((there / back - 1.0).abs() < 1e-12);
    }

    #[test]
    fn brushing_spreads_light_across_its_lines() {
        let surface = facets(-DVec3::Z, 0.05, 0.4);
        let mut random = Random::new(1, 0);
        let mut spread = [0.0; 2];
        for _ in 0..10_000 {
            if let Some((out, _)) = surface.scatter(&mut random) {
                spread[0] += out.x.abs();
                spread[1] += out.y.abs();
            }
        }
        assert!(spread[1] > 4.0 * spread[0], "{spread:?}");
    }

    #[test]
    fn nearly_flat_facets_act_like_a_mirror() {
        let direction = DVec3::new(0.6, 0.0, -0.8);
        let surface = facets(direction, 1e-3, 1e-3);
        let (s, p) = reflectance(0.8, 1.0, 0.2, 3.5);
        let mut random = Random::new(2, 0);
        for _ in 0..100 {
            let (out, chance) = surface.scatter(&mut random).unwrap();
            // Queue de loi longue : quelques degrés au plus.
            assert!(out.dot(DVec3::new(0.6, 0.0, 0.8)) > 0.99);
            assert!((chance - 0.5 * (s + p)).abs() < 1e-2);
        }
        assert!(Finish::satin(0.0).is_err() && Finish::brushed(0.1, 1.1).is_err());
    }
}
