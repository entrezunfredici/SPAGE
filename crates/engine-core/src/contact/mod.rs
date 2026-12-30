//! Contacts avec rotation et frottement.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.
//!
//! À chaque pas : les appuis sont résolus ensemble, les chocs sont traités dans
//! l'ordre du temps, les groupes trop serrés sont résolus d'un bloc, puis les
//! recouvrements restants sont écartés.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};
use std::sync::Arc;

use glam::{DMat3, DQuat, DVec3};

use crate::geometry::{self, Bounds, Gap, Piece};
use crate::manifold::manifold;
use crate::memo::{Gaps, Ways};
use crate::rotation::{Spin, world_inverse};
use crate::solver::{
    Constraint, ITERATIONS, Solid, Tolerance, iterate, iterate_from, iterate_useful, rebound,
};
use crate::{BodyId, Shape, SimulationError};

mod broad_phase;
mod cache;
mod continuous;
mod fast;
mod impact;
mod jamming;
mod resting;
mod separation;
mod settling;

use broad_phase::*;
pub(crate) use cache::Cache;
use cache::*;
use continuous::*;
pub(crate) use fast::solve_fast;
use impact::*;
use jamming::*;
use resting::*;
pub(crate) use separation::{deep, separate, untwist};
use settling::*;

/// Ce qui permet à un corps d'en toucher un autre.
#[derive(Debug, Clone)]
pub struct Collider {
    shape: Arc<dyn Shape>,
    restitution: f64,
    friction: f64,
}

/// Une forme est utilisable si chacune de ses pièces est convexe ou plane.
fn collidable(shape: &dyn Shape) -> bool {
    if shape.parts().is_empty() {
        shape.support(DVec3::X).is_some() || shape.plane_normal().is_some()
    } else {
        shape
            .parts()
            .iter()
            .all(|part| collidable(part.shape.as_ref()))
    }
}

/// Vrai si la forme contient un plan infini, qui ne peut qu'être fixe.
pub(crate) fn unbounded(shape: &dyn Shape) -> bool {
    shape.plane_normal().is_some()
        || shape
            .parts()
            .iter()
            .any(|part| unbounded(part.shape.as_ref()))
}

impl Collider {
    /// `restitution` va de 0 (aucun rebond) à 1 (rebond sans perte). La forme
    /// doit être convexe, plane ou composée de telles pièces. Sans frottement
    /// par défaut.
    pub fn new(shape: Arc<dyn Shape>, restitution: f64) -> Result<Self, SimulationError> {
        if !(0.0..=1.0).contains(&restitution) {
            return Err(SimulationError::InvalidParameter(
                "restitution",
                restitution,
            ));
        }
        if !collidable(shape.as_ref()) {
            return Err(SimulationError::IncompatibleModel(
                "contact non géré pour cette forme",
            ));
        }
        Ok(Self {
            shape,
            restitution,
            friction: 0.0,
        })
    }

    /// Coefficient de frottement de Coulomb, positif ou nul. Celui d'une paire
    /// est la moyenne géométrique des deux : il faut que les deux frottent.
    pub fn with_friction(mut self, friction: f64) -> Result<Self, SimulationError> {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(SimulationError::InvalidParameter("frottement", friction));
        }
        self.friction = friction;
        Ok(self)
    }

    /// Forme du corps.
    pub fn shape(&self) -> &dyn Shape {
        self.shape.as_ref()
    }

    pub(crate) fn friction(&self) -> f64 {
        self.friction
    }

    pub(crate) fn into_parts(self) -> (Arc<dyn Shape>, f64, f64) {
        (self.shape, self.restitution, self.friction)
    }
}

/// Ce que la résolution n'a pas pu faire exactement, cumulé sur les pas.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ContactReport {
    /// Corps qui ont dépassé le nombre de chocs suivis dans un pas et ont été
    /// résolus en groupe, sans rebond.
    pub arrested_bodies: u64,
    /// Pas où les contacts au repos ou les recouvrements n'ont pas convergé.
    pub unconverged_steps: u64,
}

/// Impulsion reçue par une pièce d'un corps pendant le dernier pas.
#[derive(Debug, Clone, Copy)]
pub struct ContactImpulse {
    /// Corps qui la reçoit, mobile ou fixe.
    pub body: BodyId,
    /// Rang de la pièce touchée (0 pour une forme simple).
    pub part: usize,
    /// L'autre corps du contact et sa pièce.
    pub other: (BodyId, usize),
    /// Point d'application dans le monde.
    pub point: DVec3,
    /// En N·s.
    pub impulse: DVec3,
    /// Vrai pour un choc, faux pour un appui qui dure tout le pas.
    pub impact: bool,
}

/// Ce que la résolution a fait pendant un pas.
#[derive(Debug, Default)]
pub(crate) struct Log {
    /// Corps qui ont rebondi, par rang.
    pub(crate) links: Vec<(usize, usize)>,
    /// Corps qui se sont poussés, appuis compris, par rang.
    pub(crate) touching: Vec<(usize, usize)>,
    pub(crate) impulses: Vec<ContactImpulse>,
    /// Énergie par cause pendant la résolution (sans `total`, `sleep` ni
    /// `residual`, mesurés par la simulation).
    pub(crate) energy: crate::EnergyBalance,
}

impl Log {
    /// Corps liés par un rebond : seuls concernés par le bilan d'énergie complet. Un
    /// appui ou un basculement lent n'y entre pas, sinon le bilan retirerait la
    /// vitesse que la gravité vient de donner et figerait les corps.
    fn bounces(&mut self, constraints: &[Constraint]) {
        for c in constraints {
            if c.restitution > 0.0 && c.push > 0.0 {
                self.links.push((c.a, c.b));
            }
        }
    }

    fn record(&mut self, solids: &[Solid], constraints: &[Constraint], impact: bool) {
        for c in constraints {
            let impulse = c.normal * c.push + c.drag;
            if impulse == DVec3::ZERO {
                continue;
            }
            self.touching.push((c.a, c.b));
            let sides = [
                (c.a, c.parts.0, c.b, c.parts.1, impulse),
                (c.b, c.parts.1, c.a, c.parts.0, -impulse),
            ];
            for (body, part, other, other_part, impulse) in sides {
                self.impulses.push(ContactImpulse {
                    body: BodyId::from_index(solids[body].id),
                    part,
                    other: (BodyId::from_index(solids[other].id), other_part),
                    point: c.point,
                    impulse,
                    impact,
                });
            }
        }
    }
}

/// Pièce simple d'un corps.
#[derive(Clone, Copy)]
struct Item<'a> {
    body: usize,
    /// Rang de la pièce dans son corps.
    part: usize,
    /// Position de la pièce dans le repère du corps.
    offset: DVec3,
    shape: &'a dyn Shape,
    /// Taille de la forme et boîte relative à la position du corps, à
    /// l'orientation du pas : calculées une fois, relues partout.
    size: f64,
    bounds: Bounds,
}

impl<'a> Item<'a> {
    /// Pièce d'un corps placé en `position` avec cette orientation.
    fn at(&self, position: DVec3, orientation: DQuat) -> Piece<'a> {
        Piece {
            shape: self.shape,
            center: position + orientation * self.offset,
            rotation: orientation,
            size: self.size,
        }
    }
}

fn flatten<'a>(
    body: usize,
    offset: DVec3,
    shape: &'a dyn Shape,
    orientation: DQuat,
    part: &mut usize,
    items: &mut Vec<Item<'a>>,
) {
    if shape.parts().is_empty() {
        let shift = orientation * offset;
        items.push(Item {
            body,
            part: *part,
            offset,
            shape,
            size: geometry::extent(shape),
            bounds: Bounds::of(shape, orientation).swept(shift, shift, 0.0),
        });
        *part += 1;
    }
    for child in shape.parts() {
        flatten(
            body,
            offset + child.offset,
            child.shape.as_ref(),
            orientation,
            part,
            items,
        );
    }
}

/// Pièces simples d'un seul corps.
fn alone(shape: &dyn Shape, orientation: DQuat) -> Vec<Item<'_>> {
    let mut items = Vec::new();
    flatten(0, DVec3::ZERO, shape, orientation, &mut 0, &mut items);
    items
}

/// Boîte d'un corps placé ainsi.
pub(crate) fn body_bounds(shape: &dyn Shape, position: DVec3, orientation: DQuat) -> Bounds {
    let mut boxes = alone(shape, orientation)
        .into_iter()
        .map(|item| item.bounds.swept(position, position, 0.0));
    let first = boxes.next().unwrap_or(Bounds {
        min: position,
        max: position,
    });
    boxes.fold(first, |all, one| Bounds {
        min: all.min.min(one.min),
        max: all.max.max(one.max),
    })
}

/// Rayon d'un corps autour de son centre.
pub(crate) fn body_radius(shape: &dyn Shape) -> f64 {
    radii(&alone(shape, DQuat::IDENTITY), 1)[0]
}

/// Vrai si une pièce de l'un est à moins de `margin` d'une pièce de l'autre.
pub(crate) fn near(
    a: (&dyn Shape, DVec3, DQuat),
    b: (&dyn Shape, DVec3, DQuat),
    margin: f64,
    gaps: &mut Gaps,
) -> bool {
    let others = alone(b.0, b.2);
    alone(a.0, a.2).iter().any(|p| {
        let around = p.bounds.swept(a.1, a.1, margin);
        others.iter().any(|q| {
            around.overlaps(&q.bounds.swept(b.1, b.1, 0.0))
                && gaps
                    .gap(p.at(a.1, a.2), q.at(b.1, b.2))
                    .is_some_and(|gap| gap.distance <= margin)
        })
    })
}

/// Points où `b` touche `a` à moins de `margin`. Tous les points géométriques,
/// chargés ou non.
pub(crate) fn touching_points(
    a: (&dyn Shape, DVec3, DQuat),
    b: (&dyn Shape, DVec3, DQuat),
    margin: f64,
    gaps: &mut Gaps,
) -> Vec<DVec3> {
    let others = alone(b.0, b.2);
    let mut found = Vec::new();
    for p in alone(a.0, a.2) {
        let around = p.bounds.swept(a.1, a.1, margin);
        for q in &others {
            if !around.overlaps(&q.bounds.swept(b.1, b.1, 0.0)) {
                continue;
            }
            let (on_a, on_b) = (p.at(a.1, a.2), q.at(b.1, b.2));
            if let Some(contact) = gaps
                .gap(on_a, on_b)
                .and_then(|gap| manifold(gap, on_a, on_b, margin))
            {
                found.extend(contact.points.iter().map(|point| point.position));
            }
        }
    }
    found
}

/// Un rapprochement d'au plus `RESTING × Δv`, où `Δv` est la vitesse ajoutée par
/// les forces en un pas, est un appui : pas de rebond.
const RESTING: f64 = 4.0;

/// Effort consacré aux contacts. Le défaut vise la précision.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Effort {
    /// Itérations au plus pour les appuis.
    pub(crate) iterations: usize,
    /// Tours au plus pour écarter les recouvrements.
    pub(crate) separations: usize,
    /// Recouvrement toléré, relatif à la taille des pièces.
    pub(crate) slop: f64,
    /// Séparation **économe** : passer au repli dès que la séparation
    /// ordinaire stagne, au lieu d'épuiser ses tours.
    pub(crate) economical: bool,
    /// Passages au plus d'un groupe de chocs élastiques en fin de pas (`settle`) ;
    /// jamais moins que `iterations`.
    pub(crate) elastic: usize,
    /// Un recouvrement qu'aucune translation ne défait est défait en tournant aussi un peu
    /// les corps, si l'appelant relit leur orientation.
    pub(crate) turning: bool,
    /// Gravats : la résolution d'ensemble de la séparation n'a qu'un petit budget.
    pub(crate) rough: bool,
}

impl Default for Effort {
    fn default() -> Self {
        Self {
            iterations: ITERATIONS,
            separations: 200,
            slop: 1e-9,
            economical: false,
            elastic: ITERATIONS,
            turning: false,
            rough: false,
        }
    }
}

pub(crate) fn solve(
    solids: &mut [Solid],
    time_step: f64,
    effort: Effort,
    cache: &Cache,
    gaps: &mut Gaps,
    report: &mut ContactReport,
    log: &mut Log,
) -> Cache {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let items = pieces(solids, &colliders);
    // Distance du point le plus éloigné : la vitesse qu'un point doit à la
    // rotation, pour les appuis comme pour les chocs.
    let radii = radii(&items, solids.len());
    let reach = reaches(&items, solids.len());

    // Vitesse ajoutée par les forces pendant ce pas : seuil entre appui et choc.
    let gained: Vec<f64> = solids
        .iter()
        .zip(&reach)
        .map(|(s, &r)| {
            (s.velocity - s.previous).length() + (s.angular - s.previous_angular).length() * r
        })
        .collect();
    let (resting, supported, resting_converged, fast) = rest(
        &items,
        solids,
        (&radii, &reach),
        &gained,
        (time_step, effort.iterations),
        &cache.resting,
        gaps,
        log,
    );

    // Part de la vitesse due aux forces du pas ; un appui l'a annulée.
    let before: Vec<(DVec3, DVec3)> = solids.iter().map(|s| (s.velocity, s.angular)).collect();
    let forced: Vec<DVec3> = solids
        .iter()
        .zip(&supported)
        .map(|(s, &held)| {
            if held {
                DVec3::ZERO
            } else {
                s.velocity - s.previous
            }
        })
        .collect();
    let jam = sweep(
        &items,
        solids,
        &reach,
        (&gained, &fast),
        &forced,
        time_step,
        gaps,
        report,
        log,
    );
    let (jammed, jam_converged, restarted) = unjam(
        &items,
        solids,
        &jam,
        &before,
        time_step,
        &cache.jammed,
        gaps,
        log,
    );
    // Un corps repris par `unjam` repart du début du pas.
    let last: Vec<Option<f64>> = jam
        .last
        .iter()
        .zip(&restarted)
        .map(|(&time, &again)| if again { None } else { time })
        .collect();
    let oriented: Vec<DQuat> = jam
        .oriented
        .iter()
        .zip(&restarted)
        .zip(solids.iter())
        .map(|((&turned, &again), s)| if again { s.orientation } else { turned })
        .collect();
    settle(
        &items,
        solids,
        (&last, &oriented),
        (&radii, &gained),
        (time_step, effort),
        gaps,
        log,
    );
    if !(resting_converged && jam_converged) {
        report.unconverged_steps += 1;
    }
    Cache { resting, jammed }
}

/// Écart à fermer entre deux pièces encore séparées, pour un mouvement prévu sur `h`.
///
/// La direction la plus courte au début du pas peut être de biais entre deux arêtes qui vont
/// passer l'une à côté de l'autre : fermer l'écart selon elle arrêterait un corps que rien ne
/// touche. La direction qui sépare les pièces en fin de pas est prise à sa place si elle les
/// sépare **déjà** : ne pas fermer un écart selon une direction qui sépare suffit à exclure
/// tout recouvrement, quelle que soit cette direction (à la rotation près, comme avant).
fn passing(gap: Gap, items: (&Item<'_>, &Item<'_>), solids: &[Solid], h: f64) -> Gap {
    let (p, q) = items;
    let (a, b) = (&solids[p.body], &solids[q.body]);
    // Déjà au contact : aucune autre direction ne les sépare davantage. Cas des appuis.
    if gap.distance <= 1e-6 * geometry::scale(p.size, q.size) {
        return gap;
    }
    let after = |s: &Solid| {
        let turn = DQuat::from_scaled_axis(s.angular * h);
        (s.start + s.velocity * h, (turn * s.orientation).normalize())
    };
    let ((end_a, turn_a), (end_b, turn_b)) = (after(a), after(b));
    let (on_a, on_b) = (p.at(end_a, turn_a), q.at(end_b, turn_b));
    let left = geometry::along(on_a, on_b, gap.normal);
    if left >= 0.0 {
        return gap;
    }
    let (from_a, from_b) = (p.at(a.start, a.orientation), q.at(b.start, b.orientation));
    geometry::gap(on_a, on_b)
        .filter(|last| last.distance > left)
        .map(|last| Gap {
            distance: geometry::along(from_a, from_b, last.normal),
            normal: last.normal,
        })
        .filter(|other| other.distance >= 0.0)
        .unwrap_or(gap)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Un seul passage répartit le départ à chaud comme des retraits successifs,
    /// groupe par groupe : une entrée va au premier groupe qui a l'un de ses corps.
    #[test]
    fn splitting_the_cache_matches_taking_group_by_group() {
        let mut full = Cache::default();
        for a in 0..12 {
            for b in [a + 1, a + 5, 99] {
                let entry = vec![(DVec3::splat(a as f64), b as f64, DVec3::X)];
                full.resting.insert([a, 0, b, 0], entry.clone());
                if (a + b) % 3 == 0 {
                    full.jammed.insert([a, 1, b, 2], entry);
                }
            }
        }
        let groups: Vec<BTreeSet<BodyId>> = [vec![3, 4], vec![8, 1, 9], vec![5], vec![40]]
            .into_iter()
            .map(|ids| ids.into_iter().map(BodyId::from_index).collect())
            .collect();
        let mut one = Cache::default();
        one.put(Cache {
            resting: full.resting.clone(),
            jammed: full.jammed.clone(),
        });
        let taken: Vec<Cache> = groups.iter().map(|g| full.take(g)).collect();
        let owner = |id: BodyId| groups.iter().position(|g| g.contains(&id));
        let split = one.split(owner, |_| false, groups.len());
        for (a, b) in taken.iter().zip(&split) {
            assert_eq!(a.resting, b.resting);
            assert_eq!(a.jammed, b.jammed);
        }
        assert_eq!(full.resting, one.resting);
        assert_eq!(full.jammed, one.jammed);
        assert!(taken.iter().any(|c| !c.resting.is_empty()));
    }
}
