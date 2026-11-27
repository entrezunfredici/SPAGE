//! Stockage des corps dans un ECS.
//!
//! **Seul module à connaître `hecs`.** Aucun type de la bibliothèque ne sort
//! d'ici, ce qui permet de la remplacer (ADR 0015). L'ordre des corps est tenu
//! par le projet : il ne dépend pas de l'ordre de parcours de l'ECS.

use std::fmt;

use crate::Particle;
use crate::quantities::{Mass, Position, Velocity};

/// Identifiant stable d'un corps : son rang de création, jamais réutilisé.
///
/// Il n'a de sens que dans la simulation qui l'a délivré.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyId(usize);

impl BodyId {
    /// Rang de création du corps, à partir de 0.
    pub fn index(self) -> usize {
        self.0
    }
}

/// Corps du monde, rangés en composants.
#[derive(Default)]
pub(crate) struct World {
    ecs: hecs::World,
    bodies: Vec<hecs::Entity>,
}

impl World {
    pub(crate) fn new() -> Self {
        Self::default()
    }

    /// Ajoute un corps formé des composants position, vitesse et masse.
    pub(crate) fn spawn(&mut self, particle: Particle) -> BodyId {
        let entity = self
            .ecs
            .spawn((particle.position(), particle.velocity(), particle.mass()));
        self.bodies.push(entity);
        BodyId(self.bodies.len() - 1)
    }

    /// Identifiants dans l'ordre de création.
    pub(crate) fn ids(&self) -> impl Iterator<Item = BodyId> + use<> {
        (0..self.bodies.len()).map(BodyId)
    }

    /// État courant d'un corps, ou `None` si l'identifiant est inconnu.
    pub(crate) fn particle(&self, id: BodyId) -> Option<Particle> {
        let entity = *self.bodies.get(id.0)?;
        Some(Particle::from_validated(
            self.component::<Position>(entity),
            self.component::<Velocity>(entity),
            self.component::<Mass>(entity),
        ))
    }

    /// Remplace l'état d'un corps existant.
    pub(crate) fn set_particle(&mut self, id: BodyId, particle: Particle) {
        let entity = self.bodies[id.0];
        self.ecs
            .insert(
                entity,
                (particle.position(), particle.velocity(), particle.mass()),
            )
            .expect("un corps identifié existe dans l'ECS");
    }

    fn component<C: hecs::Component + Copy>(&self, entity: hecs::Entity) -> C {
        *self
            .ecs
            .get::<&C>(entity)
            .expect("un corps possède position, vitesse et masse")
    }
}

impl fmt::Debug for World {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list()
            .entries(self.ids().filter_map(|id| self.particle(id)))
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use glam::DVec3;

    use super::*;

    fn particle(x: f64) -> Particle {
        Particle::new(
            Position(DVec3::new(x, 0.0, 0.0)),
            Velocity(DVec3::ZERO),
            Mass(1.0),
        )
        .unwrap()
    }

    #[test]
    fn bodies_keep_their_identifier_and_state() {
        let mut world = World::new();
        let first = world.spawn(particle(1.0));
        let second = world.spawn(particle(2.0));
        assert_ne!(first, second);

        world.set_particle(first, particle(3.0));

        assert_eq!(world.particle(first), Some(particle(3.0)));
        assert_eq!(world.particle(second), Some(particle(2.0)));
        assert_eq!(world.particle(BodyId(2)), None);
        assert_eq!(world.ids().collect::<Vec<_>>(), [first, second]);
    }
}
