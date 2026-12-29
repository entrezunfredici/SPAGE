//! Mémoire des écarts entre pièces : un calcul demandé plusieurs fois avec les
//! mêmes formes aux mêmes positions n'est fait qu'une fois.
//!
//! [`geometry::gap`] ne dépend que de ses arguments (les formes sont supposées
//! immuables) : relire une valeur donne le même résultat au bit près. La
//! comparaison porte sur les bits exacts, sans tolérance.

use std::collections::HashMap;

use glam::DVec3;

use crate::geometry::{self, Gap, Piece};
use crate::{Collider, Compute};

/// En dessous, répartir les paires coûte plus que les calculer à la suite.
const SHARED: usize = 32;

/// Adresses des deux formes et bits de leurs positions et orientations.
type Key = ([usize; 2], [u64; 14]);

/// Dernières normales connues, par adresses des deux formes. D'un pas au suivant, une normale
/// change peu : si elle sépare encore deux pièces, elles ne se touchent pas, et deux supports
/// l'ont montré au lieu d'un calcul d'écart. Une normale périmée ne trompe donc jamais : elle
/// ne montre plus rien.
#[derive(Debug, Default)]
pub(crate) struct Ways(HashMap<[usize; 2], DVec3>);

impl Ways {
    /// Au-delà, tout est oublié : les formes disparues n'encombrent pas.
    const MOST: usize = 50_000;

    pub(crate) fn learn(&mut self, a: Piece<'_>, b: Piece<'_>, gap: Option<Gap>) {
        if self.0.len() >= Self::MOST {
            self.0.clear();
        }
        if let Some(gap) = gap {
            self.0.insert([address(a), address(b)], gap.normal);
        }
    }

    /// Direction qui a séparé ces deux formes.
    pub(crate) fn of(&self, a: Piece<'_>, b: Piece<'_>) -> Option<DVec3> {
        self.0.get(&[address(a), address(b)]).copied()
    }

    /// Vrai s'il est certain que `a` et `b` sont à plus de `limit`.
    pub(crate) fn apart(&self, a: Piece<'_>, b: Piece<'_>, limit: f64) -> bool {
        // Une marge pour l'arrondi du calcul d'écart.
        let limit = limit + 1e-9 * geometry::scale(a.size, b.size);
        self.of(a, b)
            .is_some_and(|way| geometry::along(a, b, way) > limit)
    }
}

#[derive(Debug, Default)]
pub(crate) struct Gaps {
    /// Écarts demandés au pas précédent, puis pendant ce pas.
    previous: HashMap<Key, Option<Gap>>,
    current: HashMap<Key, Option<Gap>>,
    /// Formes de ces deux pas, retenues pour qu'une adresse ne soit pas
    /// réattribuée à une autre forme tant qu'un écart la désigne.
    held: [Vec<Collider>; 2],
    /// Dernière normale connue de chaque paire de formes.
    ways: Ways,
    /// Politique de calcul parallèle : elle sert aussi aux fonctions qui reçoivent
    /// cette mémoire (balayage des contacts, résolution des îlots).
    compute: Compute,
}

impl Gaps {
    /// Politique de calcul parallèle de ce pas.
    pub(crate) fn compute(&self) -> &Compute {
        &self.compute
    }

    pub(crate) fn set_compute(&mut self, compute: Compute) {
        self.compute = compute;
    }

    pub(crate) fn ways(&self) -> &Ways {
        &self.ways
    }

    pub(crate) fn ways_mut(&mut self) -> &mut Ways {
        &mut self.ways
    }

    /// À appeler au début de chaque pas avec les formes qui y participent. Ce
    /// qui n'a pas servi au pas précédent est oublié.
    pub(crate) fn next_step(&mut self, colliders: Vec<Collider>) {
        std::mem::swap(&mut self.previous, &mut self.current);
        self.current.clear();
        self.held.swap(0, 1);
        self.held[1] = colliders;
    }

    /// Calcule à l'avance, sur plusieurs cœurs, les écarts de ces paires qui
    /// manquent. Les appels suivants à [`Gaps::gap`] les relisent : le résultat
    /// est celui qu'ils auraient calculé.
    pub(crate) fn prepare<'a>(&mut self, pairs: impl Iterator<Item = (Piece<'a>, Piece<'a>)>) {
        let missing: Vec<(Key, Piece<'a>, Piece<'a>)> = pairs
            .filter(|&(a, b)| !cheap(a, b))
            .map(|(a, b)| (key(a, b), a, b))
            .filter(|(key, ..)| !self.current.contains_key(key) && !self.previous.contains_key(key))
            .collect();
        if missing.len() < SHARED {
            return;
        }
        let computed: Vec<(Key, Option<Gap>)> = self.compute.map_from(SHARED, missing.len(), |i| {
            let (key, a, b) = missing[i];
            (key, geometry::gap(a, b))
        });
        for ((_, a, b), (_, gap)) in missing.iter().zip(&computed) {
            self.ways.learn(*a, *b, *gap);
        }
        self.current.extend(computed);
    }

    /// Comme [`geometry::gap`].
    pub(crate) fn gap(&mut self, a: Piece<'_>, b: Piece<'_>) -> Option<Gap> {
        if cheap(a, b) {
            return geometry::gap(a, b);
        }
        let key = key(a, b);
        if let Some(&found) = self.current.get(&key) {
            return found;
        }
        let gap = match self.previous.get(&key) {
            Some(&found) => found,
            None => {
                let gap = geometry::gap(a, b);
                self.ways.learn(a, b, gap);
                gap
            }
        };
        self.current.insert(key, gap);
        gap
    }
}

/// Contre un plan ou entre deux sphères, calculer coûte moins que chercher.
fn cheap(a: Piece<'_>, b: Piece<'_>) -> bool {
    let sphere = |piece: Piece<'_>| piece.shape.sphere_radius().is_some();
    a.shape.plane_normal().is_some() || b.shape.plane_normal().is_some() || (sphere(a) && sphere(b))
}

fn address(piece: Piece<'_>) -> usize {
    std::ptr::from_ref(piece.shape).cast::<u8>() as usize
}

fn key(a: Piece<'_>, b: Piece<'_>) -> Key {
    let mut bits = [0; 14];
    for (slot, piece) in bits.as_chunks_mut::<7>().0.iter_mut().zip([a, b]) {
        let (p, q) = (piece.center, piece.rotation);
        let values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
        for (bit, value) in slot.iter_mut().zip(values) {
            *bit = value.to_bits();
        }
    }
    ([address(a), address(b)], bits)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use glam::{DQuat, DVec3};

    use super::*;
    use crate::Cuboid;

    #[test]
    fn gaps_prepared_on_several_cores_are_the_computed_ones() {
        let cube = Arc::new(Cuboid::new(DVec3::splat(0.5)).unwrap());
        let piece = |x: f64| Piece {
            shape: cube.as_ref(),
            center: DVec3::new(x, 0.3, 0.1),
            rotation: DQuat::from_rotation_y(x),
            size: geometry::extent(cube.as_ref()),
        };
        let mut gaps = Gaps::default();
        let places: Vec<f64> = (0..200).map(|i| 0.4 + 0.01 * f64::from(i)).collect();
        gaps.prepare(places.iter().map(|&x| (piece(x), piece(0.0))));
        assert_eq!(gaps.current.len(), places.len());
        for &x in &places {
            let expected = geometry::gap(piece(x), piece(0.0)).unwrap();
            let found = gaps.gap(piece(x), piece(0.0)).unwrap();
            assert_eq!(found.distance.to_bits(), expected.distance.to_bits());
            assert_eq!(found.normal, expected.normal);
        }
    }

    #[test]
    fn a_remembered_gap_equals_the_computed_one() {
        let cube = Arc::new(Cuboid::new(DVec3::splat(0.5)).unwrap());
        let piece = |x: f64| Piece {
            shape: cube.as_ref(),
            center: DVec3::new(x, 0.1, 0.2),
            rotation: DQuat::from_rotation_z(0.3),
            size: geometry::extent(cube.as_ref()),
        };
        let mut gaps = Gaps::default();
        // Dans le pas, d'un pas à l'autre, puis après un oubli ; des positions
        // voisines restent distinctes.
        for x in [1.5, 1.5, 1.5 + 1e-12, 3.0, 1.5] {
            for step in 0..3 {
                if step > 0 {
                    gaps.next_step(Vec::new());
                }
                let expected = geometry::gap(piece(x), piece(0.0)).unwrap();
                for _ in 0..2 {
                    let found = gaps.gap(piece(x), piece(0.0)).unwrap();
                    assert_eq!(found.distance.to_bits(), expected.distance.to_bits());
                    assert_eq!(found.normal, expected.normal);
                }
            }
        }
    }
}
