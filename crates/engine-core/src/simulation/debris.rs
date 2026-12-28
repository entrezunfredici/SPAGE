//! Petits débris : ils subissent le reste de la scène sans agir sur lui.
//! Voir `.agents/knowledge/physics/mechanics/debris.md`.
//!
//! Les autres corps sont résolus d'abord, comme si les débris n'existaient pas.
//! Chaque débris est ensuite résolu **seul**, contre les corps proches pris comme
//! un décor qui suit son mouvement du pas : pas de contact entre débris, donc pas
//! de grand groupe à résoudre ensemble.

use std::collections::BTreeMap;

use super::*;
use crate::Compute;
use crate::contact::{body_bounds, body_radius};
use crate::geometry::Bounds;

/// Pas d'immobilité avant de cesser de calculer un débris.
const STILL_STEPS: u32 = 30;
/// Vitesse d'un point (m/s) sous laquelle un débris est tenu pour immobile.
const STILL_SPEED: f64 = 0.05;
/// Débris en dessous desquels un seul fil suffit.
const SHARED: usize = 8;
/// Effort des contacts d'un débris : peu de contacts, et aucune pile à porter.
/// Un débris pris entre deux gros corps n'a pas de solution : il ne faut pas la
/// chercher longtemps.
const EFFORT: (usize, usize) = (40, 6);

/// Débris de la simulation, et depuis combien de pas chacun est immobile.
#[derive(Debug, Clone, Default)]
pub(crate) struct Debris(BTreeMap<BodyId, u32>);

impl Debris {
    pub(crate) fn insert(&mut self, id: BodyId) {
        self.0.entry(id).or_insert(0);
    }

    pub(crate) fn remove(&mut self, id: BodyId) {
        self.0.remove(&id);
    }

    pub(crate) fn wake(&mut self, id: BodyId) {
        if let Some(steps) = self.0.get_mut(&id) {
            *steps = 0;
        }
    }

    pub(crate) fn contains(&self, id: BodyId) -> bool {
        self.0.contains_key(&id)
    }

    /// Vrai pour un débris immobile, qui n'est plus calculé.
    pub(crate) fn is_still(&self, id: BodyId) -> bool {
        self.0.get(&id).is_some_and(|&steps| steps >= STILL_STEPS)
    }

    pub(crate) fn still(&self) -> usize {
        self.0.values().filter(|&&n| n >= STILL_STEPS).count()
    }

    /// Le décor a changé : tous sont calculés de nouveau.
    pub(crate) fn wake_all(&mut self) {
        self.0.values_mut().for_each(|steps| *steps = 0);
    }
}

/// Un débris avant ses contacts : état proposé, et pas d'immobilité.
struct Flight {
    next: Next,
    solid: Solid,
    radius: f64,
    steps: u32,
}

/// Ce qui est commun à tous les débris pendant un pas.
struct Rules<'a> {
    h: f64,
    step: u64,
    effort: Effort,
    /// Repère tournant : vitesses angulaires au début et à la fin, axes.
    frame: Option<((DVec3, DVec3), DQuat)>,
    warm: &'a Cache,
}

/// Un débris à la fin du pas, et ses pas d'immobilité.
pub(super) struct Settled {
    pub(super) next: Next,
    steps: u32,
    cache: Cache,
}

impl Simulation {
    /// Fait avancer les débris, une fois les autres corps résolus (`moved`).
    /// Rien n'est écrit.
    pub(super) fn resolve_debris(
        &self,
        moved: &[Next],
        step: u64,
        compute: &Compute,
    ) -> Result<Vec<Settled>, SimulationError> {
        if self.debris.0.is_empty() {
            return Ok(Vec::new());
        }
        // Les lois de force ne se partagent pas entre fils : elles sont évaluées
        // d'abord, à la suite.
        let mut flights = Vec::with_capacity(self.debris.0.len());
        for (&id, &steps) in &self.debris.0 {
            flights.extend(self.flight(id, steps, step)?);
        }
        let around = self.surroundings(moved, &flights);
        let time = self.time();
        let h = self.time_step.0;
        let rules = Rules {
            h,
            step,
            effort: Effort {
                iterations: self.effort.iterations.min(EFFORT.0),
                separations: self.effort.separations.min(EFFORT.1),
                ..self.effort
            },
            frame: (!self.frame.is_inertial()).then(|| {
                let ends = (
                    self.frame.angular_velocity(time),
                    self.frame.angular_velocity(Time(time.0 + h)),
                );
                (ends, self.frame.axes_change(time, h))
            }),
            warm: &self.cache,
        };
        let settled = compute.map_from(SHARED, flights.len(), |i| {
            settle(&flights[i], &around, &rules)
        });
        settled.into_iter().filter_map(Result::transpose).collect()
    }

    /// Vol libre d'un débris pendant ce pas, sans contact.
    fn flight(&self, id: BodyId, steps: u32, step: u64) -> Result<Option<Flight>, SimulationError> {
        let Some(collider) = self.world.collider(id) else {
            return Ok(None);
        };
        let next = self.next_state(id, step)?;
        let (current, spin) = (self.state(id), self.world.spin(id));
        let inverse_inertia = spin.map_or(DMat3::ZERO, |s| {
            world_inverse(s.orientation, s.inverse_inertia)
        });
        let radius = body_radius(collider.shape());
        let solid = Solid {
            id: id.index(),
            start: current.position().0,
            end: next.particle.position().0,
            previous: current.velocity().0,
            velocity: next.particle.velocity().0,
            orientation: spin.map_or(DQuat::IDENTITY, |s| s.orientation),
            previous_angular: spin.map_or(DVec3::ZERO, |s| inverse_inertia * s.momentum),
            angular: next
                .spin
                .map_or(DVec3::ZERO, |s| inverse_inertia * s.momentum),
            inverse_mass: 1.0 / self.inertia_with_shape(id, next.particle).0,
            inverse_inertia,
            collider,
            turned: None,
        };
        Ok(Some(Flight {
            next,
            solid,
            radius,
            steps,
        }))
    }

    /// Écrit les débris résolus.
    pub(super) fn commit_debris(&mut self, settled: Vec<Settled>) {
        for debris in settled {
            let id = debris.next.id;
            self.world.set_particle(id, debris.next.particle);
            if debris.next.spin.is_some() {
                self.world.set_spin(id, debris.next.spin);
            }
            self.cache.put(debris.cache);
            self.debris.0.insert(id, debris.steps);
        }
    }

    /// Corps que les débris peuvent toucher, avec leur boîte sur tout le pas et
    /// s'ils bougent : corps résolus, corps fixes, dormeurs proches.
    fn surroundings(&self, moved: &[Next], flights: &[Flight]) -> Vec<(Bounds, bool, Solid)> {
        let still = |id: BodyId, at: DVec3, orientation: DQuat, collider: Collider| Solid {
            id: id.index(),
            start: at,
            end: at,
            previous: DVec3::ZERO,
            velocity: DVec3::ZERO,
            orientation,
            previous_angular: DVec3::ZERO,
            angular: DVec3::ZERO,
            inverse_mass: 0.0,
            inverse_inertia: DMat3::ZERO,
            collider,
            turned: None,
        };
        let mut solids: Vec<(bool, Solid)> = Vec::new();
        for body in moved {
            let Some(collider) = self.world.collider(body.id) else {
                continue;
            };
            let velocity = body.particle.velocity().0;
            let angular = body.spin.map_or(DVec3::ZERO, |s| s.angular_velocity());
            let orientation = self
                .world
                .spin(body.id)
                .map_or(DQuat::IDENTITY, |s| s.orientation);
            let start = self.state(body.id).position().0;
            solids.push((
                true,
                Solid {
                    end: body.particle.position().0,
                    previous: velocity,
                    velocity,
                    previous_angular: angular,
                    angular,
                    turned: body.spin.map(|s| s.orientation),
                    ..still(body.id, start, orientation, collider)
                },
            ));
        }
        for (id, position, collider) in self.world.static_bodies() {
            solids.push((false, still(id, position.0, DQuat::IDENTITY, collider)));
        }
        if let Some(sleep) = &self.sleep
            && sleep.count() > 0
        {
            let movers: Vec<Mover> = flights
                .iter()
                .map(|flight| Mover {
                    body: Placed {
                        id: flight.next.id,
                        collider: flight.solid.collider.clone(),
                        position: flight.solid.start,
                        orientation: flight.solid.orientation,
                    },
                    end: flight.solid.end,
                    touch: None,
                })
                .collect();
            for (id, position, orientation, collider) in sleep.obstacles(&movers) {
                solids.push((false, still(id, position, orientation, collider)));
            }
        }
        solids
            .into_iter()
            .map(|(moves, solid)| {
                let bounds = body_bounds(solid.collider.shape(), DVec3::ZERO, solid.orientation);
                let radius = body_radius(solid.collider.shape());
                let turning = if moves {
                    (radius * solid.angular.length() * self.time_step.0).min(2.0 * radius)
                } else {
                    0.0
                };
                (bounds.swept(solid.start, solid.end, turning), moves, solid)
            })
            .collect()
    }
}

/// Un débris contre ce qui l'entoure ; `None` s'il est immobile et que rien ne
/// bouge près de lui.
fn settle(
    flight: &Flight,
    around: &[(Bounds, bool, Solid)],
    rules: &Rules<'_>,
) -> Result<Option<Settled>, SimulationError> {
    let &Flight {
        next: Next {
            id,
            particle,
            mut spin,
        },
        ref solid,
        radius,
        steps,
    } = flight;
    let h = rules.h;
    // Marge : ce qu'un pas de pesanteur ou de rotation peut ajouter.
    let margin = 0.01 + (2.0 * radius).min(radius * solid.angular.length() * h);
    let reach = body_bounds(solid.collider.shape(), DVec3::ZERO, solid.orientation).swept(
        solid.start,
        solid.end,
        margin,
    );
    let near: Vec<&(Bounds, bool, Solid)> = around
        .iter()
        .filter(|(bounds, ..)| bounds.overlaps(&reach))
        .collect();
    if steps >= STILL_STEPS && near.iter().all(|(_, moves, _)| !moves) {
        return Ok(None);
    }
    let rotation =
        |spin: Option<Spin>| spin.map_or(0.0, |s| 0.5 * s.angular_velocity().dot(s.momentum));
    let mass = 1.0 / solid.inverse_mass;
    let free = 0.5 * mass * solid.velocity.length_squared() + rotation(spin);
    let force = (solid.velocity - solid.previous) / (solid.inverse_mass * h);
    // Plus grande vitesse d'un point de ce qui l'entoure.
    let fastest = near
        .iter()
        .filter(|(_, moves, _)| *moves)
        .map(|(.., s)| s.velocity.length() + s.angular.length() * body_radius(s.collider.shape()))
        .fold(0.0, f64::max);

    let mut solids = Vec::with_capacity(1 + near.len());
    solids.push(solid.clone());
    solids.extend(near.into_iter().map(|(.., other)| other.clone()));
    let mut gaps = Gaps::default();
    gaps.set_compute(Compute::serial());
    let cache = contact::solve(
        &mut solids,
        h,
        rules.effort,
        rules.warm,
        &mut gaps,
        &mut ContactReport::default(),
        &mut Log::default(),
    );
    if let Some(spin) = &mut spin {
        let change = solids[0].angular - solid.angular;
        if change != DVec3::ZERO {
            spin.momentum += solid.inverse_inertia.inverse() * change;
        }
        match (solids[0].turned, rules.frame) {
            (Some(orientation), None) => spin.orientation = orientation,
            (_, Some((ends, change))) => spin.turn_in_frame(h, ends, change),
            _ => spin.turn(h),
        }
        solids[0].orientation = spin.orientation;
    }
    // Le décor finit lui aussi le pas à son orientation.
    for other in &mut solids[1..] {
        other.orientation = other.turned.unwrap_or(other.orientation);
    }
    let from = solids[0].end;
    let mut pulls = vec![DVec3::ZERO; solids.len()];
    pulls[0] = force.normalize_or_zero();
    contact::separate(
        &mut solids,
        &pulls,
        rules.effort,
        &mut gaps,
        &mut Vec::new(),
    );
    pay_for_lift(&mut solids[0], force, from);

    // Heurté par un corps infiniment lourd de vitesse `V`, un corps de vitesse `u`
    // repart au plus à `u + 2 V`. Pincé entre deux gros corps, il serait éjecté bien
    // plus vite : ses vitesses sont ramenées à cette borne.
    let most = 0.5 * mass * ((2.0 * free / mass).sqrt() + 2.0 * fastest).powi(2);
    let mut velocity = solids[0].velocity;
    let energy = 0.5 * mass * velocity.length_squared() + rotation(spin);
    let speed = |velocity: DVec3, spin: Option<Spin>| {
        velocity.length() + radius * spin.map_or(0.0, |s| s.angular_velocity().length())
    };
    let steps = if speed(velocity, spin) <= STILL_SPEED {
        steps.saturating_add(1)
    } else {
        0
    };
    let factor = if steps >= STILL_STEPS {
        0.0
    } else if energy > most {
        (most / energy).sqrt()
    } else {
        1.0
    };
    velocity *= factor;
    if let Some(spin) = &mut spin {
        spin.momentum *= factor;
        if !(spin.orientation.is_finite() && spin.momentum.is_finite()) {
            return Err(SimulationError::NonFiniteStep(rules.step, id));
        }
    }
    let particle = Particle::new(Position(solids[0].end), Velocity(velocity), particle.mass())
        .map_err(|_| SimulationError::NonFiniteStep(rules.step, id))?;
    Ok(Some(Settled {
        next: Next { id, particle, spin },
        steps,
        cache,
    }))
}
