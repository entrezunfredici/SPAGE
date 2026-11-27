//! Stockage des corps dans un ECS.
//!
//! **Seul module à connaître `hecs`.** Aucun type de la bibliothèque ne sort
//! d'ici, ce qui permet de la remplacer (ADR 0015). L'ordre des corps est tenu
//! par le projet : il ne dépend pas de l'ordre de parcours de l'ECS.
//!
//! Un corps mobile a les composants position, vitesse et masse ; un corps fixe a
//! une position et une forme, sans vitesse ni masse.

use std::fmt;
use std::sync::Arc;

use crate::quantities::{Mass, Position, Velocity};
use crate::rotation::Spin;
use crate::{Collider, Particle, Shape};

/// Composant : forme du corps et, s'il heurte les autres, restitution et
/// frottement.
#[derive(Debug, Clone)]
struct Form {
    shape: Arc<dyn Shape>,
    contact: Option<(f64, f64)>,
}

/// Identifiant stable d'un corps : son rang de création, jamais réutilisé.
///
/// Il n'a de sens que dans la simulation qui l'a délivré.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyId(usize);

impl BodyId {
    pub(crate) fn from_index(index: usize) -> Self {
        Self(index)
    }

    /// Rang de création du corps, à partir de 0.
    pub fn index(self) -> usize {
        self.0
    }
}

/// Corps du monde, rangés en composants.
#[derive(Default)]
pub(crate) struct World {
    ecs: hecs::World,
    /// `None` après retrait, pour ne jamais réattribuer un identifiant.
    bodies: Vec<Option<hecs::Entity>>,
}

impl World {
    pub(crate) fn new() -> Self {
        Self::default()
    }

    /// Ajoute un corps mobile.
    pub(crate) fn spawn(&mut self, particle: Particle) -> BodyId {
        let entity = self
            .ecs
            .spawn((particle.position(), particle.velocity(), particle.mass()));
        self.register(entity)
    }

    /// Ajoute un corps fixe.
    pub(crate) fn spawn_static(&mut self, position: Position, collider: Collider) -> BodyId {
        let (shape, restitution, friction) = collider.into_parts();
        let form = Form {
            shape,
            contact: Some((restitution, friction)),
        };
        let entity = self.ecs.spawn((position, form));
        self.register(entity)
    }

    fn register(&mut self, entity: hecs::Entity) -> BodyId {
        self.bodies.push(Some(entity));
        BodyId(self.bodies.len() - 1)
    }

    fn entity(&self, id: BodyId) -> Option<hecs::Entity> {
        self.bodies.get(id.0).copied().flatten()
    }

    /// Retire un corps. Retourne `false` si l'identifiant est inconnu.
    pub(crate) fn despawn(&mut self, id: BodyId) -> bool {
        let Some(entity) = self.entity(id) else {
            return false;
        };
        self.bodies[id.0] = None;
        self.ecs.despawn(entity).is_ok()
    }

    fn present(&self) -> impl Iterator<Item = BodyId> {
        (0..self.bodies.len())
            .map(BodyId)
            .filter(|&id| self.entity(id).is_some())
    }

    /// Corps mobiles, dans l'ordre de création.
    pub(crate) fn dynamic_ids(&self) -> Vec<BodyId> {
        self.present()
            .filter(|&id| self.particle(id).is_some())
            .collect()
    }

    /// Corps fixes, dans l'ordre de création.
    pub(crate) fn static_bodies(&self) -> Vec<(BodyId, Position, Collider)> {
        self.present()
            .filter(|&id| self.particle(id).is_none())
            .filter_map(|id| Some((id, self.component(self.entity(id)?)?, self.collider(id)?)))
            .collect()
    }

    /// État d'un corps mobile ; `None` s'il est fixe, retiré ou inconnu.
    pub(crate) fn particle(&self, id: BodyId) -> Option<Particle> {
        let entity = self.entity(id)?;
        Some(Particle::from_validated(
            self.component::<Position>(entity)?,
            self.component::<Velocity>(entity)?,
            self.component::<Mass>(entity)?,
        ))
    }

    /// Remplace l'état d'un corps mobile existant.
    pub(crate) fn set_particle(&mut self, id: BodyId, particle: Particle) {
        let entity = self.entity(id).expect("corps présent");
        self.ecs
            .insert(
                entity,
                (particle.position(), particle.velocity(), particle.mass()),
            )
            .expect("un corps identifié existe dans l'ECS");
    }

    fn form(&self, id: BodyId) -> Option<Form> {
        let entity = self.entity(id)?;
        self.ecs
            .get::<&Form>(entity)
            .ok()
            .map(|form| (*form).clone())
    }

    pub(crate) fn shape(&self, id: BodyId) -> Option<Arc<dyn Shape>> {
        self.form(id).map(|form| form.shape)
    }

    /// Restitution et frottement du corps, s'il heurte les autres.
    pub(crate) fn contact(&self, id: BodyId) -> Option<(f64, f64)> {
        self.form(id)?.contact
    }

    /// `None` si le corps n'a pas de forme ou ne heurte pas.
    pub(crate) fn collider(&self, id: BodyId) -> Option<Collider> {
        let form = self.form(id)?;
        let (restitution, friction) = form.contact?;
        Collider::new(form.shape, restitution)
            .and_then(|collider| collider.with_friction(friction))
            .ok()
    }

    pub(crate) fn set_shape(
        &mut self,
        id: BodyId,
        shape: Arc<dyn Shape>,
        contact: Option<(f64, f64)>,
    ) {
        let entity = self.entity(id).expect("corps présent");
        self.ecs
            .insert_one(entity, Form { shape, contact })
            .expect("un corps identifié existe dans l'ECS");
    }

    /// État de rotation ; `None` pour un corps qui ne tourne pas.
    pub(crate) fn spin(&self, id: BodyId) -> Option<Spin> {
        self.component(self.entity(id)?)
    }

    pub(crate) fn set_spin(&mut self, id: BodyId, spin: Option<Spin>) {
        let entity = self.entity(id).expect("corps présent");
        match spin {
            Some(spin) => self
                .ecs
                .insert_one(entity, spin)
                .expect("un corps identifié existe dans l'ECS"),
            None => {
                // Absent : rien à retirer.
                let _ = self.ecs.remove_one::<Spin>(entity);
            }
        }
    }

    fn component<C: hecs::Component + Copy>(&self, entity: hecs::Entity) -> Option<C> {
        self.ecs.get::<&C>(entity).ok().map(|value| *value)
    }
}

impl fmt::Debug for World {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list()
            .entries(self.present().filter_map(|id| self.particle(id)))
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
        assert_eq!(world.dynamic_ids(), [first, second]);

        assert!(world.despawn(first));
        assert!(!world.despawn(first));
        let third = world.spawn(particle(4.0));
        assert_eq!(third.index(), 2);
        assert_eq!(world.dynamic_ids(), [second, third]);
    }
}
