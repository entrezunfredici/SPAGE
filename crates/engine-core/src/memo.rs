//! Mémoire des écarts entre pièces : un calcul demandé plusieurs fois avec les
//! mêmes formes aux mêmes positions n'est fait qu'une fois.
//!
//! [`geometry::gap`] ne dépend que de ses arguments (les formes sont supposées
//! immuables) : relire une valeur donne le même résultat au bit près. La
//! comparaison porte sur les bits exacts, sans tolérance.

use std::collections::HashMap;

use crate::Collider;
use crate::geometry::{self, Gap, Piece};

/// Adresses des deux formes et bits de leurs positions et orientations.
type Key = ([usize; 2], [u64; 14]);

#[derive(Debug, Default)]
pub(crate) struct Gaps {
    /// Écarts demandés au pas précédent, puis pendant ce pas.
    previous: HashMap<Key, Option<Gap>>,
    current: HashMap<Key, Option<Gap>>,
    /// Formes de ces deux pas, retenues pour qu'une adresse ne soit pas
    /// réattribuée à une autre forme tant qu'un écart la désigne.
    held: [Vec<Collider>; 2],
}

impl Gaps {
    /// À appeler au début de chaque pas avec les formes qui y participent. Ce
    /// qui n'a pas servi au pas précédent est oublié.
    pub(crate) fn next_step(&mut self, colliders: Vec<Collider>) {
        std::mem::swap(&mut self.previous, &mut self.current);
        self.current.clear();
        self.held.swap(0, 1);
        self.held[1] = colliders;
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
            None => geometry::gap(a, b),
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

fn key(a: Piece<'_>, b: Piece<'_>) -> Key {
    let address = |piece: Piece<'_>| std::ptr::from_ref(piece.shape).cast::<u8>() as usize;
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
