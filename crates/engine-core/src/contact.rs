//! Contacts avec rotation et frottement.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.
//!
//! À chaque pas : les appuis sont résolus ensemble, les chocs sont traités dans
//! l'ordre du temps, les groupes trop serrés sont résolus d'un bloc, puis les
//! recouvrements restants sont écartés.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::sync::Arc;

use glam::{DQuat, DVec3};

use crate::geometry::{self, Bounds, Piece};
use crate::manifold::manifold;
use crate::solver::{Constraint, ITERATIONS, Solid, iterate, rebound};
use crate::{BodyId, Shape, SimulationError};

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
    pub(crate) impulses: Vec<ContactImpulse>,
}

impl Log {
    /// Corps liés par un rebond : seuls concernés par le bilan d'énergie. Un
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
}

impl<'a> Item<'a> {
    /// Pièce d'un corps placé en `position` avec cette orientation.
    fn at(&self, position: DVec3, orientation: DQuat) -> Piece<'a> {
        Piece {
            shape: self.shape,
            center: position + orientation * self.offset,
            rotation: orientation,
        }
    }

    /// Boîte relative à la position du corps.
    fn bounds(&self, orientation: DQuat) -> Bounds {
        let shift = orientation * self.offset;
        Bounds::of(self.shape, orientation).swept(shift, shift, 0.0)
    }
}

fn flatten<'a>(
    body: usize,
    offset: DVec3,
    shape: &'a dyn Shape,
    part: &mut usize,
    items: &mut Vec<Item<'a>>,
) {
    if shape.parts().is_empty() {
        items.push(Item {
            body,
            part: *part,
            offset,
            shape,
        });
        *part += 1;
    }
    for child in shape.parts() {
        flatten(
            body,
            offset + child.offset,
            child.shape.as_ref(),
            part,
            items,
        );
    }
}

/// Paires dont les boîtes se touchent (tri puis balayage sur `x`), triées pour
/// un résultat reproductible.
fn candidates(items: &[Item<'_>], solids: &[Solid], boxes: &[Bounds]) -> Vec<(usize, usize)> {
    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by(|&a, &b| boxes[a].min.x.total_cmp(&boxes[b].min.x));
    let mut pairs = Vec::new();
    for (rank, &first) in order.iter().enumerate() {
        for &second in &order[rank + 1..] {
            if boxes[second].min.x > boxes[first].max.x {
                break;
            }
            let (a, b) = (items[first].body, items[second].body);
            let movable = solids[a].inverse_mass + solids[b].inverse_mass > 0.0;
            if a != b && movable && boxes[first].overlaps(&boxes[second]) {
                pairs.push((first.min(second), first.max(second)));
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// Rayon du corps autour de son centre ; nul pour un plan.
fn radius(items: &[Item<'_>], body: usize) -> f64 {
    items
        .iter()
        .filter(|item| item.body == body)
        .map(|item| item.offset.length() + Bounds::of(item.shape, DQuat::IDENTITY).size())
        .filter(|size| size.is_finite())
        .fold(0.0, f64::max)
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
}

impl Default for Effort {
    fn default() -> Self {
        Self {
            iterations: ITERATIONS,
            separations: 200,
            slop: 1e-9,
        }
    }
}

/// Identifie une paire de pièces d'un pas à l'autre.
type Key = [usize; 4];

/// Impulsions des appuis du pas précédent, par point (démarrage à chaud) :
/// bras de levier sur `a`, impulsion normale, impulsion de frottement.
pub(crate) type Cache = BTreeMap<Key, Vec<(DVec3, f64, DVec3)>>;

pub(crate) fn solve(
    solids: &mut [Solid],
    time_step: f64,
    iterations: usize,
    cache: &Cache,
    report: &mut ContactReport,
    log: &mut Log,
) -> Cache {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let mut items = Vec::new();
    for (body, collider) in colliders.iter().enumerate() {
        flatten(body, DVec3::ZERO, collider.shape(), &mut 0, &mut items);
    }
    let radii: Vec<f64> = (0..solids.len()).map(|b| radius(&items, b)).collect();

    // Vitesse ajoutée par les forces pendant ce pas : seuil entre appui et choc.
    let gained: Vec<f64> = solids
        .iter()
        .zip(&radii)
        .map(|(s, &r)| {
            (s.velocity - s.previous).length() + (s.angular - s.previous_angular).length() * r
        })
        .collect();
    let (impulses, supported, resting_converged) = rest(
        &items,
        solids,
        &radii,
        &gained,
        (time_step, iterations),
        cache,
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
    let jam = sweep(&items, solids, &gained, &forced, time_step, report, log);
    let jam_converged = unjam(&items, solids, &jam, &before, time_step, log);
    if !(resting_converged && jam_converged) {
        report.unconverged_steps += 1;
    }
    impulses
}

/// Appuis : tous résolus ensemble par impulsions successives.
///
/// Un contact est « au repos » si le rapprochement des centres ne dépasse pas ce
/// que les forces ont ajouté pendant le pas ; au-delà, c'est un choc, traité par
/// le balayage. Un point qui se précipite à cause de la seule **rotation** est
/// invisible au balayage : son rebond est donc traité ici.
fn rest(
    items: &[Item<'_>],
    solids: &mut [Solid],
    radii: &[f64],
    gained: &[f64],
    (time_step, iterations): (f64, usize),
    cache: &Cache,
    log: &mut Log,
) -> (Cache, Vec<bool>, bool) {
    let spin: Vec<f64> = solids
        .iter()
        .zip(radii)
        .map(|(s, &r)| s.angular.length() * r)
        .collect();
    let largest = gained.iter().chain(&spin).copied().fold(0.0, f64::max);
    if largest == 0.0 {
        return (Cache::new(), vec![false; solids.len()], true);
    }

    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let bounds = item.bounds(solid.orientation);
            let margin = RESTING * largest * time_step + 1e-9 * bounds.size().min(1.0);
            bounds.swept(solid.start, solid.start, margin)
        })
        .collect();
    let mut constraints = Vec::new();
    let mut owners: Vec<Key> = Vec::new();
    for (first, second) in candidates(items, solids, &boxes) {
        let (p, q) = (items[first], items[second]);
        let (a, b) = (&solids[p.body], &solids[q.body]);
        let slack = 1e-9 * geometry::scale(p.shape, q.shape);
        let gain = gained[p.body].max(gained[q.body]);
        let margin = (RESTING * gain + spin[p.body] + spin[q.body]) * time_step + slack;
        let Some(found) = manifold(
            p.at(a.start, a.orientation),
            q.at(b.start, b.orientation),
            margin,
        ) else {
            continue;
        };
        let threshold = RESTING * gain + slack / time_step;
        let centers = (a.start, b.start);
        if -found.normal.dot(a.velocity - b.velocity) > threshold {
            continue;
        }
        let restitution = a.collider.restitution.min(b.collider.restitution);
        let key = [a.id, p.part, b.id, q.part];
        let previous = cache.get(&key);
        for point in found.points {
            let mut c = Constraint::new(
                solids,
                (p.body, q.body),
                point.position,
                centers,
                found.normal,
            );
            let approach = -c.relative(solids).dot(c.normal);
            // Compression jusqu'à fermer l'écart ; le rebond vient ensuite.
            c.target = -point.gap.max(0.0) / time_step;
            if approach > threshold && point.gap <= approach * time_step {
                c.restitution = restitution;
                c.target = 0.0;
            }
            // Reprendre l'impulsion du point le plus proche au pas précédent.
            let reach = 0.1 * geometry::scale(p.shape, q.shape);
            if let Some(&(arm, push, drag)) = previous.and_then(|points| {
                points.iter().min_by(|x, y| {
                    (x.0 - c.arm_a)
                        .length_squared()
                        .total_cmp(&(y.0 - c.arm_a).length_squared())
                })
            }) && (arm - c.arm_a).length() <= reach
            {
                c.push = push;
                c.drag = drag - c.normal * drag.dot(c.normal);
            }
            c.parts = (p.part, q.part);
            constraints.push(c);
            owners.push(key);
        }
    }

    let untouched: Vec<(DVec3, DVec3)> = solids.iter().map(|s| (s.velocity, s.angular)).collect();
    for c in &constraints {
        c.apply(solids, c.normal * c.push + c.drag);
    }
    let residual = iterate(solids, &mut constraints, 1e-8 * largest, iterations);
    rebound(solids, &mut constraints, 1e-8 * largest, iterations);
    // Au-delà d'un millième de la vitesse gagnée par pas, l'écart est signalé.
    let converged = residual <= 1e-3 * largest;

    log.record(solids, &constraints, false);
    log.bounces(&constraints);
    let mut held = vec![false; solids.len()];
    let mut kept = Cache::new();
    for (c, key) in constraints.iter().zip(owners) {
        if c.push > 0.0 {
            held[c.a] = true;
            held[c.b] = true;
            let compression = c.push / (1.0 + c.restitution);
            kept.entry(key)
                .or_default()
                .push((c.arm_a, compression, c.drag));
        }
    }
    for ((solid, &held), (velocity, angular)) in solids.iter_mut().zip(&held).zip(untouched) {
        if !held || solid.inverse_mass == 0.0 {
            // Aucune impulsion nette : l'état intégré est conservé tel quel.
            solid.velocity = velocity;
            solid.angular = angular;
        } else {
            solid.end = solid.start + solid.velocity * time_step;
        }
    }
    (kept, held, converged)
}

/// Au-delà, un corps n'est plus suivi choc par choc.
const IMPACTS_PER_BODY: u32 = 32;

/// Trajectoire d'un corps pendant le balayage du pas, repéré de 0 à 1.
struct Track {
    position: DVec3,
    /// Instant auquel `position` est valable.
    time: f64,
    /// Déplacement qu'aurait le corps sur un pas entier.
    motion: DVec3,
    impacts: u32,
    arrested: bool,
    version: u32,
}

impl Track {
    fn at(&self, time: f64) -> DVec3 {
        self.position + self.motion * (time - self.time)
    }
}

#[derive(Debug, Clone, Copy)]
struct Event {
    time: f64,
    pair: (usize, usize),
    versions: (u32, u32),
}

impl Ord for Event {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.time
            .total_cmp(&other.time)
            .then_with(|| self.pair.cmp(&other.pair))
            .then_with(|| self.versions.cmp(&other.versions))
    }
}

impl PartialOrd for Event {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Event {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl Eq for Event {}

fn predict(
    items: &[Item<'_>],
    solids: &[Solid],
    tracks: &[Track],
    resting: &[f64],
    pair: (usize, usize),
    now: f64,
    queue: &mut BinaryHeap<Reverse<Event>>,
) {
    let (p, q) = (items[pair.0], items[pair.1]);
    let (a, b) = (&tracks[p.body], &tracks[q.body]);
    let (turn_a, turn_b) = (solids[p.body].orientation, solids[q.body].orientation);
    let remaining = 1.0 - now;
    let (from_a, from_b) = (a.at(now), b.at(now));
    let swept = |item: &Item<'_>, turn: DQuat, from: DVec3, motion: DVec3| {
        item.bounds(turn)
            .swept(from, from + motion * remaining, 0.0)
    };
    if !swept(&p, turn_a, from_a, a.motion).overlaps(&swept(&q, turn_b, from_b, b.motion)) {
        return;
    }
    // Un rapprochement aussi lent qu'un appui n'est pas un choc.
    let slack = (1e-9 * geometry::scale(p.shape, q.shape))
        .max(resting[p.body].max(resting[q.body]) * remaining);
    let motion = (a.motion - b.motion) * remaining;
    if let Some(fraction) =
        geometry::impact(p.at(from_a, turn_a), q.at(from_b, turn_b), motion, slack)
    {
        queue.push(Reverse(Event {
            time: now + fraction * remaining,
            pair,
            versions: (a.version, b.version),
        }));
    }
}

/// Impulsions d'un choc, à l'instant `now` du pas. Retourne la normale, ou
/// `None` si aucun point n'a besoin d'impulsion.
#[allow(clippy::too_many_arguments)]
fn collide(
    solids: &mut [Solid],
    (a, b): (usize, usize),
    (p, q): (Piece<'_>, Piece<'_>),
    centers: (DVec3, DVec3),
    gained: &[f64],
    forced: &[DVec3],
    now: f64,
    parts: (usize, usize),
    log: &mut Log,
) -> Option<DVec3> {
    let distance = geometry::gap(p, q)?.distance;
    let margin = 1e-6 * geometry::scale(p.shape, q.shape);
    let found = manifold(p, q, distance.max(0.0) + margin)?;

    // Vitesses à l'instant du choc : les forces n'ont encore agi que sur la
    // partie écoulée du pas.
    for body in [a, b] {
        let later = forced[body] * (1.0 - now);
        solids[body].velocity -= later;
    }
    let restitution = solids[a]
        .collider
        .restitution
        .min(solids[b].collider.restitution);
    let threshold = RESTING * gained[a].max(gained[b]);
    let mut constraints: Vec<Constraint> = found
        .points
        .iter()
        .map(|point| {
            let mut c = Constraint::new(solids, (a, b), point.position, centers, found.normal);
            c.parts = parts;
            let approach = -c.relative(solids).dot(c.normal);
            // Un rapprochement dû aux seules forces du pas ne rebondit pas.
            if approach > threshold {
                c.restitution = restitution;
            }
            c
        })
        .collect();
    let fastest = constraints
        .iter()
        .map(|c| c.relative(solids).length())
        .fold(0.0, f64::max);
    iterate(solids, &mut constraints, 1e-13 * fastest, ITERATIONS);
    rebound(solids, &mut constraints, 1e-13 * fastest, ITERATIONS);
    for body in [a, b] {
        let later = forced[body] * (1.0 - now);
        solids[body].velocity += later;
    }
    log.record(solids, &constraints, true);
    log.bounces(&constraints);
    // Les centres peuvent se rapprocher alors que la rotation éloigne les points.
    constraints
        .iter()
        .any(|c| c.push > 0.0)
        .then_some(found.normal)
}

/// Détection continue : chaque choc est traité à son instant, le plus tôt en
/// premier, puis les trajectoires touchées sont recalculées. Les orientations
/// restent celles du début du pas.
fn sweep(
    items: &[Item<'_>],
    solids: &mut [Solid],
    gained: &[f64],
    forced: &[DVec3],
    time_step: f64,
    report: &mut ContactReport,
    log: &mut Log,
) -> Jam {
    let mut tracks: Vec<Track> = solids
        .iter()
        .map(|s| Track {
            position: s.start,
            time: 0.0,
            motion: s.end - s.start,
            impacts: 0,
            arrested: false,
            version: 0,
        })
        .collect();
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            item.bounds(solid.orientation)
                .swept(solid.start, solid.end, 0.0)
        })
        .collect();
    // Déplacement par pas en dessous duquel un rapprochement est un appui.
    let resting: Vec<f64> = gained.iter().map(|g| RESTING * g * time_step).collect();
    let mut queue = BinaryHeap::new();
    for pair in candidates(items, solids, &boxes) {
        predict(items, solids, &tracks, &resting, pair, 0.0, &mut queue);
    }

    let mut jam = Jam {
        arrested: vec![false; solids.len()],
        impacts: Vec::new(),
    };
    while let Some(Reverse(event)) = queue.pop() {
        let (p, q) = (items[event.pair.0], items[event.pair.1]);
        let (a, b) = (p.body, q.body);
        if event.versions != (tracks[a].version, tracks[b].version) {
            continue;
        }
        let now = event.time;
        for body in [a, b] {
            tracks[body].position = tracks[body].at(now);
            tracks[body].time = now;
        }
        let centers = (tracks[a].position, tracks[b].position);
        let pieces = (
            p.at(centers.0, solids[a].orientation),
            q.at(centers.1, solids[b].orientation),
        );
        let Some(normal) = collide(
            solids,
            (a, b),
            pieces,
            centers,
            gained,
            forced,
            now,
            (p.part, q.part),
            log,
        ) else {
            continue;
        };

        if solids[a].inverse_mass > 0.0 && solids[b].inverse_mass > 0.0 {
            jam.impacts.push((a, b));
        }

        // Un corps arrêté arrête ceux qui l'atteignent : rien ne se traverse et
        // le nombre de chocs reste borné.
        let contagion = tracks[a].arrested || tracks[b].arrested;
        for body in [a, b] {
            if solids[body].inverse_mass == 0.0 {
                continue;
            }
            let track = &mut tracks[body];
            track.impacts += 1;
            if !track.arrested && (contagion || track.impacts > IMPACTS_PER_BODY) {
                track.arrested = true;
                report.arrested_bodies += 1;
            }
            track.motion = if track.arrested {
                DVec3::ZERO
            } else {
                solids[body].velocity * time_step
            };
            track.version += 1;
        }
        // La rotation peut laisser les centres se rapprocher alors que le point
        // de contact s'éloigne : le déplacement ne doit pas le suivre.
        let closing = normal.dot(tracks[a].motion - tracks[b].motion);
        let total = solids[a].inverse_mass + solids[b].inverse_mass;
        if closing < 0.0 && total > 0.0 {
            tracks[a].motion -= normal * (closing * solids[a].inverse_mass / total);
            tracks[b].motion += normal * (closing * solids[b].inverse_mass / total);
        }

        for (other, item) in items.iter().enumerate() {
            for (index, body) in [(event.pair.0, a), (event.pair.1, b)] {
                let movable = solids[body].inverse_mass + solids[item.body].inverse_mass > 0.0;
                let pair = (index.min(other), index.max(other));
                // Deux convexes qui viennent de se choquer s'éloignent.
                if solids[body].inverse_mass > 0.0
                    && item.body != body
                    && movable
                    && pair != event.pair
                {
                    predict(items, solids, &tracks, &resting, pair, now, &mut queue);
                }
            }
        }
    }

    for (solid, track) in solids.iter_mut().zip(&tracks) {
        if track.impacts > 0 {
            solid.end = if track.arrested {
                track.position
            } else {
                track.at(1.0)
            };
        }
    }
    jam.arrested = tracks.iter().map(|track| track.arrested).collect();
    jam
}

/// Ce que le balayage n'a pas pu suivre.
struct Jam {
    arrested: Vec<bool>,
    /// Paires de corps mobiles qui se sont choquées pendant le pas.
    impacts: Vec<(usize, usize)>,
}

/// Les contacts trop serrés pour être suivis un par un sont résolus d'un bloc.
///
/// Tous les corps reliés par un choc à un corps arrêté reprennent leur vitesse
/// d'avant le balayage, puis chaque paire proche reçoit la contrainte « fermer
/// l'écart au plus ». Aucune énergie n'est créée, mais les rebonds de ce groupe
/// sont perdus pour ce pas.
fn unjam(
    items: &[Item<'_>],
    solids: &mut [Solid],
    jam: &Jam,
    before: &[(DVec3, DVec3)],
    time_step: f64,
    log: &mut Log,
) -> bool {
    let mut grouped = jam.arrested.clone();
    if !grouped.contains(&true) {
        return true;
    }
    loop {
        let mut grew = false;
        for &(a, b) in &jam.impacts {
            if grouped[a] != grouped[b] {
                grouped[a] = true;
                grouped[b] = true;
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
    for ((solid, &inside), &(velocity, angular)) in solids.iter_mut().zip(&grouped).zip(before) {
        if inside && solid.inverse_mass > 0.0 {
            solid.velocity = velocity;
            solid.angular = angular;
        }
    }

    let mut constraints: Vec<Constraint> = Vec::new();
    let mut known = BTreeSet::new();
    let mut residual = 0.0;
    let mut moved = grouped.clone();
    // Les vitesses changent : de nouvelles paires peuvent apparaître.
    for _ in 0..4 {
        let boxes: Vec<Bounds> = items
            .iter()
            .map(|item| {
                let solid = &solids[item.body];
                let reach = if moved[item.body] && solid.inverse_mass > 0.0 {
                    solid.start + solid.velocity * time_step
                } else {
                    solid.end
                };
                let bounds = item.bounds(solid.orientation);
                bounds.swept(solid.start, reach, 1e-6 * bounds.size().min(1.0))
            })
            .collect();
        let mut added = false;
        for (first, second) in candidates(items, solids, &boxes) {
            let (p, q) = (items[first], items[second]);
            if !(moved[p.body] || moved[q.body]) || !known.insert((first, second)) {
                continue;
            }
            let (a, b) = (&solids[p.body], &solids[q.body]);
            let centers = (a.start, b.start);
            let Some(found) = manifold(
                p.at(a.start, a.orientation),
                q.at(b.start, b.orientation),
                f64::INFINITY,
            ) else {
                continue;
            };
            added = true;
            for point in found.points {
                let mut c = Constraint::new(
                    solids,
                    (p.body, q.body),
                    point.position,
                    centers,
                    found.normal,
                );
                c.target = -point.gap.max(0.0) / time_step;
                c.parts = (p.part, q.part);
                constraints.push(c);
            }
        }
        if !added {
            break;
        }
        let fastest = solids
            .iter()
            .map(|s| s.velocity.length())
            .fold(0.0, f64::max);
        residual = iterate(solids, &mut constraints, 1e-6 * fastest, ITERATIONS) / fastest.max(1.0);
        for c in constraints.iter().filter(|c| c.push > 0.0) {
            moved[c.a] = true;
            moved[c.b] = true;
        }
    }
    log.record(solids, &constraints, true);
    for (solid, &inside) in solids.iter_mut().zip(&moved) {
        if inside && solid.inverse_mass > 0.0 {
            solid.end = solid.start + solid.velocity * time_step;
        }
    }
    residual <= 1e-3
}

/// Écarte les recouvrements restants en **translation** seule, sans changer les
/// vitesses. Tourner un corps ici changerait son énergie de rotation. Retourne
/// `false` s'il en reste.
pub(crate) fn separate(solids: &mut [Solid], effort: Effort) -> bool {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let mut items = Vec::new();
    for (body, collider) in colliders.iter().enumerate() {
        flatten(body, DVec3::ZERO, collider.shape(), &mut 0, &mut items);
    }
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let bounds = item.bounds(solid.orientation);
            bounds.swept(solid.end, solid.end, 0.1 * bounds.size().min(1.0))
        })
        .collect();
    let pairs = candidates(&items, solids, &boxes);
    for _ in 0..effort.separations {
        let mut clear = true;
        for &(first, second) in &pairs {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (p.body, q.body);
            let Some(gap) = geometry::gap(
                p.at(solids[a].end, solids[a].orientation),
                q.at(solids[b].end, solids[b].orientation),
            ) else {
                continue;
            };
            if gap.distance < -effort.slop * geometry::scale(p.shape, q.shape) {
                clear = false;
                let inverse = solids[a].inverse_mass + solids[b].inverse_mass;
                let correction = gap.normal * (-gap.distance / inverse);
                let (to_a, to_b) = (
                    correction * solids[a].inverse_mass,
                    correction * solids[b].inverse_mass,
                );
                solids[a].end += to_a;
                solids[b].end -= to_b;
            }
        }
        if clear {
            return true;
        }
    }
    false
}
