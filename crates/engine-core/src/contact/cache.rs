//! Mémoire des impulsions d'un pas à l'autre (départ à chaud).

use super::*;

/// Identifie une paire de pièces d'un pas à l'autre.
pub(super) type Key = [usize; 4];

/// Impulsions par point : bras de levier sur `a`, impulsion normale, impulsion
/// de frottement.
pub(super) type Impulses = BTreeMap<Key, Vec<(DVec3, f64, DVec3)>>;

/// Impulsions du pas précédent, d'où la résolution repart (démarrage à chaud).
#[derive(Debug, Default, Clone)]
pub(crate) struct Cache {
    /// Appuis.
    pub(super) resting: Impulses,
    /// Groupes trop serrés.
    pub(super) jammed: Impulses,
}

impl Cache {
    /// Retire ce qui concerne ces corps (la référence de [`Self::split`]).
    #[cfg(test)]
    pub(crate) fn take(&mut self, bodies: &BTreeSet<BodyId>) -> Self {
        let split = |all: &mut Impulses| {
            let inside = |key: &Key| {
                [key[0], key[2]]
                    .into_iter()
                    .any(|id| bodies.contains(&BodyId::from_index(id)))
            };
            let keys: Vec<Key> = all.keys().copied().filter(inside).collect();
            keys.into_iter()
                .filter_map(|key| all.remove_entry(&key))
                .collect()
        };
        Self {
            resting: split(&mut self.resting),
            jammed: split(&mut self.jammed),
        }
    }

    /// Retire en un passage les impulsions de `count` lots de corps : une entrée
    /// va au premier lot (`owner` : rang du lot d'un corps) qui contient l'un de
    /// ses deux corps. Équivaut à des retraits successifs, lot par lot (test).
    /// Une entrée dont l'un des corps vérifie `stay` reste.
    pub(crate) fn split(
        &mut self,
        owner: impl Fn(BodyId) -> Option<usize>,
        stay: impl Fn(BodyId) -> bool,
        count: usize,
    ) -> Vec<Self> {
        let mut parts: Vec<Self> = (0..count).map(|_| Self::default()).collect();
        for (all, pick) in [
            (
                &mut self.resting,
                (|part: &mut Self| &mut part.resting) as fn(&mut Self) -> &mut Impulses,
            ),
            (&mut self.jammed, |part: &mut Self| &mut part.jammed),
        ] {
            let moves: Vec<(Key, usize)> = all
                .keys()
                .filter_map(|key| {
                    if [key[0], key[2]]
                        .into_iter()
                        .any(|id| stay(BodyId::from_index(id)))
                    {
                        return None;
                    }
                    let first = [key[0], key[2]]
                        .into_iter()
                        .filter_map(|id| owner(BodyId::from_index(id)))
                        .min()?;
                    Some((*key, first))
                })
                .collect();
            for (key, part) in moves {
                if let Some(value) = all.remove(&key) {
                    pick(&mut parts[part]).insert(key, value);
                }
            }
        }
        parts
    }

    /// Remet ce qui avait été retiré.
    pub(crate) fn put(&mut self, other: Self) {
        self.resting.extend(other.resting);
        self.jammed.extend(other.jammed);
    }

    /// Retire les clés de `other` : l'inverse de [`Self::put`] quand elles
    /// n'y étaient pas avant.
    pub(crate) fn forget(&mut self, other: &Self) {
        for key in other.resting.keys() {
            self.resting.remove(key);
        }
        for key in other.jammed.keys() {
            self.jammed.remove(key);
        }
    }
}

/// Impulsion du point le plus proche de celui de `c` au pas précédent, à moins
/// d'un dixième de la taille des pièces.
pub(super) fn recall(
    previous: &Impulses,
    key: &Key,
    c: &Constraint,
    (p, q): (Item<'_>, Item<'_>),
) -> Option<(f64, DVec3)> {
    let away = |arm: DVec3| (arm - c.arm_a).length_squared();
    let &(arm, push, drag) = previous
        .get(key)?
        .iter()
        .min_by(|x, y| away(x.0).total_cmp(&away(y.0)))?;
    let reach = 0.1 * geometry::scale(p.size, q.size);
    ((arm - c.arm_a).length() <= reach).then(|| (push, drag - c.normal * drag.dot(c.normal)))
}
