//! Ce qui sonne dans la scène : chocs et cassures du dernier pas.

use std::collections::BTreeMap;

use engine_core::{BodyId, ContactImpulse, DQuat, DVec3};
use physics_structures::PartId;

use super::{Mesh, Scene, TIME_STEP, bounds};
use crate::sound::{Blow, Cause, GRAIN_STEPS, Hold, Noise, Obstacle};

/// Un choc ou un glissement plus lent, en m/s, ne s'entend pas.
const AUDIBLE: f64 = 0.05;

/// Points et impulsions, par pièce touchée, corps et pièce d'en face.
type Touching = BTreeMap<(PartId, BodyId, Option<PartId>), Vec<Blow>>;
/// Appuis du dernier pas et pièce en face, par pièce qui les reçoit.
type Resting = BTreeMap<PartId, Vec<(ContactImpulse, Option<PartId>)>>;
/// Position, vitesse et rotation d'un corps avant le pas.
pub(super) type Motion = (DVec3, DVec3, DVec3);

impl Scene {
    /// Bruits du dernier pas, une seule fois.
    pub fn take_noises(&mut self) -> Vec<Noise> {
        std::mem::take(&mut self.noises)
    }

    /// Mouvement de tous les corps, à relever avant un pas : les chocs le changent.
    pub(super) fn motions(&self) -> BTreeMap<BodyId, Motion> {
        self.objects
            .keys()
            .filter_map(|&id| {
                let body = self.structures.body(id)?;
                let particle = self.simulation.body(body)?;
                let turn = self
                    .simulation
                    .rotation(body)
                    .map_or(DVec3::ZERO, |rotation| rotation.angular_velocity);
                Some((body, (particle.position().0, particle.velocity().0, turn)))
            })
            .collect()
    }

    /// Note les chocs du dernier pas, pièce par pièce. Oublie ceux d'avant.
    pub(super) fn listen(&mut self, motions: &BTreeMap<BodyId, Motion>) {
        self.noises.clear();
        self.heard += 1;
        let sliding = self.heard.is_multiple_of(GRAIN_STEPS);
        // Une pièce frappée en plusieurs points par un même corps sonne une fois.
        let mut hits: Touching = BTreeMap::new();
        let mut slides: Touching = BTreeMap::new();
        for contact in self.simulation.contact_impulses() {
            let table = match (contact.impact, sliding) {
                (true, _) => &mut hits,
                (false, true) => &mut slides,
                (false, false) => continue,
            };
            let Some((id, other)) = self.sounding(contact) else {
                continue;
            };
            table
                .entry((id, contact.other.0, other))
                .or_default()
                .push((contact.point, contact.impulse));
        }
        if hits.is_empty() && slides.is_empty() {
            return;
        }
        let resting = self.resting();
        // Vitesse avant le pas ; un corps fixe, ou le sol, n'en a pas.
        let velocity = |body: BodyId, point: DVec3| {
            motions
                .get(&body)
                .map_or(DVec3::ZERO, |&(at, speed, turn)| {
                    speed + turn.cross(point - at)
                })
        };
        for ((id, against, other), mut blows) in hits {
            let Some((position, orientation)) = self.placed(id) else {
                continue;
            };
            let body = self.moving_mass(id);
            let facing = other.and_then(|other| {
                Some((self.structures.material(other)?, self.moving_mass(other)))
            });
            // Vitesse d'approche la plus forte, dans le sens de la poussée.
            let own = self.structures.body(id);
            let approach = |&(point, impulse): &Blow| {
                let near = own.map_or(DVec3::ZERO, |own| velocity(own, point));
                (velocity(against, point) - near).dot(impulse.normalize_or_zero())
            };
            let speed = blows.iter().map(approach).fold(0.0, f64::max);
            if speed < AUDIBLE {
                continue;
            }
            let back = orientation.inverse();
            for (point, impulse) in &mut blows {
                *point = back * (*point - position);
                *impulse = back * *impulse;
            }
            let cause = Cause::Strike {
                blows,
                speed,
                body,
                other: facing,
            };
            self.noises.extend(self.noise(id, cause, &resting));
        }
        for ((id, against, _), mut blows) in slides {
            let (Some((position, orientation)), Some(own)) =
                (self.placed(id), self.structures.body(id))
            else {
                continue;
            };
            let back = orientation.inverse();
            let (mut load, mut power) = (0.0, 0.0);
            for (point, impulse) in &mut blows {
                // Le frottement suit le glissement ; le reste est la force d'appui.
                let slip = velocity(own, *point) - velocity(against, *point);
                let along = slip.normalize_or_zero();
                let push = (*impulse - impulse.dot(along) * along) / TIME_STEP;
                load += push.length();
                power += push.length() * slip.length();
                *point = back * (*point - position);
                *impulse = back * push;
            }
            let speed = power / load;
            if speed.is_nan() || speed < AUDIBLE {
                continue;
            }
            let cause = Cause::Slide {
                pushes: blows,
                speed,
                body: self.moving_mass(id),
            };
            self.noises.extend(self.noise(id, cause, &resting));
        }
    }

    /// Pièce qui reçoit ce contact et pièce en face (`None` : le sol). Le corps du
    /// joueur, mou, ne fait rien sonner.
    fn sounding(&self, contact: &ContactImpulse) -> Option<(PartId, Option<PartId>)> {
        let id = self.structures.part_at(contact.body, contact.part)?;
        let (body, rank) = contact.other;
        let other = self.structures.part_at(body, rank);
        (other.is_some() || body == self.ground).then_some((id, other))
    }

    /// Range les appuis du dernier pas une fois pour tous ses bruits : les relire tous
    /// à chaque bruit coûtait le produit du nombre de bruits et de contacts.
    fn resting(&self) -> Resting {
        let mut resting = Resting::new();
        let contacts = self.simulation.contact_impulses().iter();
        for contact in contacts.filter(|contact| !contact.impact) {
            if let Some((id, other)) = self.sounding(contact) {
                resting.entry(id).or_default().push((*contact, other));
            }
        }
        resting
    }

    /// Ce qui touche durablement la pièce, et l'étouffe.
    fn holds(
        &self,
        id: PartId,
        (position, orientation): (DVec3, DQuat),
        resting: &Resting,
    ) -> Vec<Hold> {
        let back = orientation.inverse();
        let contacts = resting.get(&id).into_iter().flatten();
        contacts
            .map(|&(contact, other)| {
                let facing = other.and_then(|other| {
                    Some((
                        self.structures.material(other)?,
                        self.objects.get(&other)?.mass,
                    ))
                });
                Hold {
                    point: back * (contact.point - position),
                    force: back * contact.impulse / TIME_STEP,
                    other: facing,
                }
            })
            .collect()
    }

    /// Les pièces à faces planes, qui renvoient le son.
    pub fn obstacles(&self) -> Vec<Obstacle> {
        self.objects
            .iter()
            .filter_map(|(&id, object)| {
                let (position, orientation) = self.placed(id)?;
                let (low, high) = bounds(object.shape.as_ref(), DVec3::ZERO, DQuat::IDENTITY);
                Some(Obstacle {
                    id: id.index(),
                    hitbox: object.hitbox.clone(),
                    radius: low.abs().max(high.abs()).length(),
                    position,
                    orientation,
                    material: self.structures.material(id)?,
                })
            })
            .collect()
    }

    /// Masse du corps qui porte la pièce ; infinie s'il est fixé au sol.
    fn moving_mass(&self, id: PartId) -> f64 {
        if self.structures.anchored(id) {
            return f64::INFINITY;
        }
        let body = self.structures.body(id);
        body.and_then(|body| self.simulation.body(body))
            .map_or(f64::INFINITY, |particle| particle.mass().0)
    }

    /// Note la cassure d'une pièce : chaque morceau, libéré, se met à vibrer.
    pub(super) fn crack(&mut self, pieces: &[PartId]) {
        let placed: Vec<_> = pieces
            .iter()
            .filter_map(|&id| Some((id, self.placed(id)?, self.objects.get(&id)?.volume)))
            .collect();
        let volume: f64 = placed.iter().map(|(_, _, volume)| volume).sum();
        let middle = placed
            .iter()
            .map(|(_, (position, _), volume)| *position * *volume)
            .sum::<DVec3>()
            / volume;
        let resting = self.resting();
        for &(id, (position, orientation), volume) in &placed {
            let (Some(object), Some(material)) =
                (self.objects.get(&id), self.structures.material(id))
            else {
                continue;
            };
            let toward = (orientation.inverse() * (middle - position)).normalize_or_zero();
            let Some(point) = object.shape.support(toward) else {
                continue;
            };
            // En flexion, la moitié de la section tire, de 0 à la résistance.
            let force = 0.25 * material.strength.tension * volume.powf(2.0 / 3.0) * toward;
            let noise = self.noise(id, Cause::Snap { point, force }, &resting);
            self.noises.extend(noise);
        }
    }

    fn noise(&self, id: PartId, cause: Cause, resting: &Resting) -> Option<Noise> {
        let object = self.objects.get(&id)?;
        let fragment = match object.visual.mesh {
            Mesh::Fragment(number) => self.fragments.get(&number).cloned(),
            _ => None,
        };
        let (position, orientation) = self.placed(id)?;
        Some(Noise {
            part: id.index(),
            holds: self.holds(id, (position, orientation), resting),
            material: self.structures.material(id)?,
            mesh: object.visual.mesh,
            scale: object.visual.scale,
            fragment,
            mass: object.mass,
            position,
            cause,
            time: 0.0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Kind, decor, material};
    use super::*;
    use crate::build::Form;

    /// Dalle lâchée sur le bloc du chantier à cette vitesse : chocs et cassures entendus.
    fn heard(name: &str, speed: f64) -> (Vec<Noise>, Vec<Noise>) {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let mut slab = decor(
            DVec3::new(1.4, 0.0, 0.47),
            Form::Block,
            DVec3::new(1.6, 0.4, 0.05),
            [0.5; 3],
        )
        .unwrap();
        slab.material = material(name);
        slab.mass = slab.material.density * slab.model.volume;
        slab.velocity = -speed * DVec3::Z;
        scene.add(slab, &[]).unwrap();
        let mut all = Vec::new();
        for _ in 0..30 {
            scene.step().unwrap();
            all.extend(scene.take_noises());
        }
        all.into_iter()
            .partition(|noise| matches!(noise.cause, Cause::Strike { .. }))
    }

    #[test]
    fn a_pushed_slab_scrapes_until_it_stops_and_is_held_by_the_ground() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let size = DVec3::new(0.6, 0.4, 0.1);
        let mut slab = decor(DVec3::new(-3.0, 0.0, 0.05), Form::Block, size, [0.5; 3]).unwrap();
        slab.velocity = 2.0 * DVec3::X;
        let weight = slab.mass * engine_core::EARTH_GRAVITY;
        scene.add(slab, &[]).unwrap();
        let mut heard = Vec::new();
        // μ g = 4,9 m/s² : arrêt au bout de 0,41 s.
        for step in 0..120 {
            scene.step().unwrap();
            for noise in scene.take_noises() {
                if let Cause::Slide { pushes, speed, .. } = &noise.cause {
                    let load: f64 = pushes.iter().map(|(_, f)| f.length()).sum();
                    let held: f64 = noise.holds.iter().map(|h| h.force.length()).sum();
                    heard.push((f64::from(step) * TIME_STEP, *speed, load, held));
                }
            }
        }
        assert!((9..=13).contains(&heard.len()), "{heard:?}");
        for &(time, speed, load, held) in &heard {
            assert!((speed - (2.0 - 4.9 * time)).abs() < 0.15, "{time} {speed}");
            assert!((load / weight - 1.0).abs() < 0.1, "{load} {weight}");
            // Appui et frottement : √(1 + μ²).
            assert!(
                (held / load - 1.25_f64.sqrt()).abs() < 0.05,
                "{held} {load}"
            );
        }
        assert_eq!(scene.obstacles().len(), 2);
    }

    #[test]
    fn a_gentle_blow_rings_and_a_hard_one_also_cracks() {
        let (strikes, snaps) = heard("ACIER", 1.0);
        assert!(snaps.is_empty());
        // La dalle et le bloc sonnent tous les deux, à la vitesse du choc :
        // √(1² + 2 g · 4,5 cm), à un pas de gravité près.
        for name in ["ACIER", "PIN"] {
            let speed = strikes.iter().find_map(|noise| match noise.cause {
                Cause::Strike { speed, .. } if noise.material.name == name => Some(speed),
                _ => None,
            });
            assert!(
                speed.is_some_and(|v| (v - 1.37).abs() < 0.1),
                "{name} {speed:?}"
            );
        }
        let (_, snaps) = heard("CALCAIRE", 12.0);
        assert!(snaps.len() >= 2, "{}", snaps.len());
        for noise in &snaps {
            assert!(noise.fragment.is_some());
            let Cause::Snap { force, .. } = noise.cause else {
                unreachable!()
            };
            assert!(force.is_finite() && force.length() > 0.0);
        }
    }
}
