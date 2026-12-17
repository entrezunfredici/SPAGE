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
use crate::memo::Gaps;
use crate::solver::{Constraint, ITERATIONS, Solid, iterate, iterate_useful, rebound};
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

/// Pièces simples de tous les corps, à leur orientation actuelle.
fn pieces<'a>(solids: &[Solid], colliders: &'a [Collider]) -> Vec<Item<'a>> {
    let mut items = Vec::new();
    for (body, (collider, solid)) in colliders.iter().zip(solids).enumerate() {
        let (shape, turn) = (collider.shape(), solid.orientation);
        flatten(body, DVec3::ZERO, shape, turn, &mut 0, &mut items);
    }
    items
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

/// Les deux pièces d'une paire, là où leurs corps commencent le pas.
fn at_start<'a>(
    items: &[Item<'a>],
    solids: &[Solid],
    (first, second): (usize, usize),
) -> (Piece<'a>, Piece<'a>) {
    let (p, q) = (items[first], items[second]);
    let (a, b) = (&solids[p.body], &solids[q.body]);
    (p.at(a.start, a.orientation), q.at(b.start, b.orientation))
}

/// Rayon de chacun des `count` corps autour de son centre ; nul pour un plan.
fn radii(items: &[Item<'_>], count: usize) -> Vec<f64> {
    let mut radii = vec![0.0_f64; count];
    for item in items {
        let size = item.offset.length() + item.size;
        if size.is_finite() {
            radii[item.body] = radii[item.body].max(size);
        }
    }
    radii
}

/// Plus grande distance d'un point de chaque corps à son centre : borne de la
/// vitesse qu'un point doit à la rotation. Plus grande que [`radii`], qui ne
/// donne que le demi-côté (un coin de cube est à `√3` fois plus loin). La boîte
/// de la pièce dans son repère contient la forme ; une sphère a son rayon.
fn reaches(items: &[Item<'_>], count: usize) -> Vec<f64> {
    let mut reaches = vec![0.0_f64; count];
    for item in items {
        let far = item.shape.sphere_radius().unwrap_or_else(|| {
            let local = Bounds::of(item.shape, DQuat::IDENTITY);
            local.min.abs().max(local.max.abs()).length()
        });
        let reach = item.offset.length() + far;
        if reach.is_finite() {
            reaches[item.body] = reaches[item.body].max(reach);
        }
    }
    reaches
}

/// Premières prédictions de collision : à partir de ce nombre de paires, on les
/// répartit sur plusieurs cœurs.
const PARALLEL_PAIRS: usize = 512;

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

/// Impulsions par point : bras de levier sur `a`, impulsion normale, impulsion
/// de frottement.
type Impulses = BTreeMap<Key, Vec<(DVec3, f64, DVec3)>>;

/// Impulsions du pas précédent, d'où la résolution repart (démarrage à chaud).
#[derive(Debug, Default)]
pub(crate) struct Cache {
    /// Appuis.
    resting: Impulses,
    /// Groupes trop serrés.
    jammed: Impulses,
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
    pub(crate) fn split(
        &mut self,
        owner: impl Fn(BodyId) -> Option<usize>,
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
}

/// Impulsion du point le plus proche de celui de `c` au pas précédent, à moins
/// d'un dixième de la taille des pièces.
fn recall(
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

pub(crate) fn solve(
    solids: &mut [Solid],
    time_step: f64,
    iterations: usize,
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
    let (resting, supported, resting_converged) = rest(
        &items,
        solids,
        (&radii, &reach),
        &gained,
        (time_step, iterations),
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
        &items, solids, &reach, &gained, &forced, time_step, gaps, report, log,
    );
    let (jammed, jam_converged) = unjam(
        &items,
        solids,
        &jam,
        &before,
        time_step,
        &cache.jammed,
        gaps,
        log,
    );
    if !(resting_converged && jam_converged) {
        report.unconverged_steps += 1;
    }
    Cache { resting, jammed }
}

/// Appuis : tous résolus ensemble par impulsions successives.
///
/// Un contact est « au repos » si le rapprochement des centres ne dépasse pas ce
/// que les forces ont ajouté pendant le pas ; au-delà, c'est un choc, traité par
/// le balayage. Un point qui se précipite à cause de la seule **rotation** et
/// qui est déjà à portée rebondit ici ; plus loin, le balayage, qui suit la
/// rotation, le voit.
#[allow(clippy::too_many_arguments)]
fn rest(
    items: &[Item<'_>],
    solids: &mut [Solid],
    (radii, reach): (&[f64], &[f64]),
    gained: &[f64],
    (time_step, iterations): (f64, usize),
    previous: &Impulses,
    gaps: &mut Gaps,
    log: &mut Log,
) -> (Impulses, Vec<bool>, bool) {
    // Portée due à la rotation, avec le demi-côté et non la distance du coin :
    // elle ne fait que partager les contacts entre appuis et balayage, qui voit
    // les autres. Avec le coin, plus de contacts lointains entrent ici, et à
    // 150 itérations les tas (24 graines) créent `1,3 J` au lieu de `0,5 J`.
    let spin: Vec<f64> = solids
        .iter()
        .zip(radii)
        .map(|(s, &r)| s.angular.length() * r)
        .collect();
    let largest = gained.iter().chain(&spin).copied().fold(0.0, f64::max);
    if largest == 0.0 {
        return (Impulses::new(), vec![false; solids.len()], true);
    }

    // Marge propre à chaque corps : la somme de deux couvre celle de la paire, plus
    // bas. Un corps qui tourne vite n'élargit donc que ses propres recherches.
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let reach = (RESTING * gained[item.body] + spin[item.body]) * time_step;
            let margin = reach + 1e-9 * geometry::scale(item.size, item.size);
            item.bounds.swept(solid.start, solid.start, margin)
        })
        .collect();
    let mut constraints = Vec::new();
    let mut owners: Vec<Key> = Vec::new();
    let pairs = candidates(items, solids, &boxes);
    gaps.prepare(pairs.iter().map(|&pair| at_start(items, solids, pair)));
    for &(first, second) in &pairs {
        let (p, q) = (items[first], items[second]);
        let (a, b) = (&solids[p.body], &solids[q.body]);
        let slack = 1e-9 * geometry::scale(p.size, q.size);
        let gain = gained[p.body].max(gained[q.body]);
        let margin = (RESTING * gain + spin[p.body] + spin[q.body]) * time_step + slack;
        let (on_a, on_b) = (p.at(a.start, a.orientation), q.at(b.start, b.orientation));
        let Some(found) = gaps
            .gap(on_a, on_b)
            .and_then(|gap| manifold(gap, on_a, on_b, margin))
        else {
            continue;
        };
        let threshold = RESTING * gain + slack / time_step;
        let centers = (a.start, b.start);
        if -found.normal.dot(a.velocity - b.velocity) > threshold {
            continue;
        }
        let restitution = a.collider.restitution.min(b.collider.restitution);
        let key = [a.id, p.part, b.id, q.part];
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
            if let Some((push, drag)) = recall(previous, &key, &c, (p, q)) {
                (c.push, c.drag) = (push, drag);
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
    let residual = iterate(
        gaps.compute(),
        solids,
        &mut constraints,
        1e-8 * largest,
        iterations,
    );
    rebound(
        gaps.compute(),
        solids,
        &mut constraints,
        1e-8 * largest,
        iterations,
    );
    // Au-delà d'un millième de la vitesse gagnée par pas, l'écart est signalé.
    let converged = residual <= 1e-3 * largest;

    log.record(solids, &constraints, false);
    log.bounces(&constraints);
    let mut held = vec![false; solids.len()];
    let mut kept = Impulses::new();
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
    // Tenu seulement si les contacts ont changé sa vitesse de plus d'un millième
    // de ce que les forces lui ont donné. En dessous, l'impulsion est négligée et
    // l'état intégré est gardé : `start + v h` est d'ordre un, et retirerait
    // `½ m g² h²` par pas à des corps qui volent ensemble avec Verlet.
    for (((held, solid), (velocity, angular)), (&gain, &radius)) in held
        .iter_mut()
        .zip(solids.iter())
        .zip(&untouched)
        .zip(gained.iter().zip(reach))
    {
        let change =
            (solid.velocity - *velocity).length() + (solid.angular - *angular).length() * radius;
        if change <= 1e-3 * gain {
            *held = false;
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

/// Précision demandée aux groupes serrés, relative à la plus grande vitesse.
const JAM_ACCURACY: f64 = 1e-4;

/// Au-delà, un corps n'est plus suivi choc par choc.
const IMPACTS_PER_BODY: u32 = 32;

/// Trajectoire d'un corps pendant le balayage du pas, repéré de 0 à 1.
struct Track {
    position: DVec3,
    /// Instant auquel `position` et `orientation` sont valables.
    time: f64,
    orientation: DQuat,
    /// Vitesse angulaire (rad/s) depuis `time`.
    angular: DVec3,
    /// Angle déjà parcouru depuis le début du pas (rad).
    angle: f64,
    /// Un choc a changé la rotation pendant le pas.
    rotated: bool,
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

    /// Orientation à l'instant `time` du pas (de 0 à 1), `h` la durée du pas :
    /// vitesse angulaire constante entre deux chocs.
    fn turned(&self, time: f64, h: f64) -> DQuat {
        (DQuat::from_scaled_axis(self.angular * ((time - self.time) * h)) * self.orientation)
            .normalize()
    }

    /// Déplacement possible d'un point à `radius` du centre, dû à la rotation
    /// depuis le début du pas jusqu'à sa fin : jamais plus de `2 radius`.
    fn spread(&self, h: f64, radius: f64) -> f64 {
        (radius * (self.angle + self.angular.length() * (1.0 - self.time) * h)).min(2.0 * radius)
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
    tracks: &[Track],
    (radii, h): (&[f64], f64),
    resting: &[f64],
    pair: (usize, usize),
    now: f64,
) -> Option<Event> {
    let (p, q) = (items[pair.0], items[pair.1]);
    let (a, b) = (&tracks[p.body], &tracks[q.body]);
    let remaining = 1.0 - now;
    let (from_a, from_b) = (a.at(now), b.at(now));
    let (turn_a, turn_b) = (a.turned(now, h), b.turned(now, h));
    let swept = |item: &Item<'_>, track: &Track, from: DVec3| {
        let turning = track.spread(h, radii[item.body]);
        item.bounds
            .swept(from, from + track.motion * remaining, turning)
    };
    if !swept(&p, a, from_a).overlaps(&swept(&q, b, from_b)) {
        return None;
    }
    // Un rapprochement aussi lent qu'un appui n'est pas un choc.
    let scale = geometry::scale(p.size, q.size);
    let slack = (1e-9 * scale).max(resting[p.body].max(resting[q.body]) * remaining);
    let motion = (a.motion - b.motion) * remaining;
    // Déplacement des points dû à la rotation, sur le reste du pas.
    let spins =
        (a.angular.length() * radii[p.body] + b.angular.length() * radii[q.body]) * remaining * h;
    // Aucun point ne se rapproche plus vite que `|Δx| + spins` : en dessous du
    // seuil d'un appui, aucune branche ne peut trouver de choc.
    if motion.length() + spins <= slack {
        return None;
    }
    let fraction = if spins <= 1e-9 * scale {
        geometry::impact(p.at(from_a, turn_a), q.at(from_b, turn_b), motion, slack)?
    } else {
        // Avancée conservative avec rotation (Mirtich 1996) : l'écart ne se
        // ferme pas plus vite que le rapprochement des centres selon la normale,
        // plus `|ω| r` pour chaque corps. Avancer de `écart / vitesse` ne
        // dépasse donc jamais le premier contact.
        let at = |u: f64| {
            let time = now + u * remaining;
            (
                p.at(a.at(time), a.turned(time, h)),
                q.at(b.at(time), b.turned(time, h)),
            )
        };
        let tolerance = 1e-6 * scale;
        let (first_a, first_b) = at(0.0);
        let mut gap = geometry::gap(first_a, first_b)?;
        // Déjà au contact, l'avancée ne progresse plus : choc tout de suite si
        // un point approche plus vite qu'un appui, rotation comprise. `collide`
        // retient alors tous les points atteints avant la fin du pas.
        if gap.distance <= tolerance {
            let found = manifold(gap, first_a, first_b, tolerance + motion.length() + spins)?;
            let (speed_a, speed_b) = (a.motion / h, b.motion / h);
            let hit = found.points.iter().any(|point| {
                let relative = speed_a + a.angular.cross(point.position - from_a)
                    - speed_b
                    - b.angular.cross(point.position - from_b);
                let approach = -found.normal.dot(relative) * remaining * h;
                approach > slack && point.gap <= approach + tolerance
            });
            return hit.then_some(Event {
                time: now,
                pair,
                versions: (a.version, b.version),
            });
        }
        let mut u = 0.0;
        for _ in 0..ADVANCES {
            let rate = (-gap.normal.dot(motion)).max(0.0) + spins;
            u += gap.distance / rate;
            if u >= 1.0 {
                return None;
            }
            let (moved_a, moved_b) = at(u);
            gap = geometry::gap(moved_a, moved_b)?;
            if gap.distance <= tolerance {
                break;
            }
        }
        if (-gap.normal.dot(motion)).max(0.0) + spins <= slack {
            return None;
        }
        u
    };
    Some(Event {
        time: now + fraction * remaining,
        pair,
        versions: (a.version, b.version),
    })
}

/// Pas au plus de l'avancée conservative : au-delà, le contact est pris à
/// l'endroit atteint, sans l'avoir dépassé.
const ADVANCES: usize = 200;

/// Impulsions d'un choc, à l'instant `now` du pas. Retourne la normale, ou
/// `None` si aucun point n'a besoin d'impulsion.
#[allow(clippy::too_many_arguments)]
fn collide(
    solids: &mut [Solid],
    (a, b): (usize, usize),
    (p, q): (Piece<'_>, Piece<'_>),
    centers: (DVec3, DVec3),
    (radii, gained): (&[f64], &[f64]),
    forced: &[DVec3],
    (now, time_step): (f64, f64),
    parts: (usize, usize),
    gaps: &mut Gaps,
    log: &mut Log,
) -> Option<DVec3> {
    let gap = gaps.gap(p, q)?;
    let touching = gap.distance.max(0.0) + 1e-6 * geometry::scale(p.size, q.size);
    // Points que le mouvement (translation et rotation) peut amener au contact
    // avant la fin du pas. Une face presque parallèle à l'autre touche par ses
    // quatre coins à quelques micromètres près : n'en retenir qu'un ferait
    // tourner le corps sans raison.
    let remaining = (1.0 - now) * time_step;
    let reach = ((solids[a].velocity - solids[b].velocity).length()
        + solids[a].angular.length() * radii[a]
        + solids[b].angular.length() * radii[b])
        * remaining;
    let found = manifold(gap, p, q, touching + reach)?;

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
            // Atteint avant la fin du pas : il fait partie du choc, comme dans les
            // appuis. Sinon, il ferme son écart sans le dépasser ; `separate`
            // l'écarterait après coup sans retirer sa vitesse.
            if point.gap > touching && point.gap > approach * remaining {
                c.target = -point.gap / remaining;
                return c;
            }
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
    iterate(
        gaps.compute(),
        solids,
        &mut constraints,
        1e-13 * fastest,
        ITERATIONS,
    );
    rebound(
        gaps.compute(),
        solids,
        &mut constraints,
        1e-13 * fastest,
        ITERATIONS,
    );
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
#[allow(clippy::too_many_arguments)]
fn sweep(
    items: &[Item<'_>],
    solids: &mut [Solid],
    radii: &[f64],
    gained: &[f64],
    forced: &[DVec3],
    time_step: f64,
    gaps: &mut Gaps,
    report: &mut ContactReport,
    log: &mut Log,
) -> Jam {
    let mut tracks: Vec<Track> = solids
        .iter()
        .map(|s| Track {
            position: s.start,
            time: 0.0,
            orientation: s.orientation,
            angular: s.angular,
            angle: 0.0,
            rotated: false,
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
            let turning = tracks[item.body].spread(time_step, radii[item.body]);
            item.bounds.swept(solid.start, solid.end, turning)
        })
        .collect();
    // Déplacement par pas en dessous duquel un rapprochement est un appui.
    let resting: Vec<f64> = gained.iter().map(|g| RESTING * g * time_step).collect();
    // Les premières prédictions sont indépendantes. La file les range par
    // instant puis par paire : leur ordre d'arrivée n'importe pas.
    let pairs = candidates(items, solids, &boxes);
    let look =
        |&pair: &(usize, usize)| predict(items, &tracks, (radii, time_step), &resting, pair, 0.0);
    // En dessous, réveiller les threads coûte plus que le calcul.
    let first: Vec<Event> = gaps
        .compute()
        .map_from(PARALLEL_PAIRS, pairs.len(), |i| look(&pairs[i]))
        .into_iter()
        .flatten()
        .collect();
    let mut queue: BinaryHeap<Reverse<Event>> = first.into_iter().map(Reverse).collect();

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
            let track = &mut tracks[body];
            track.orientation = track.turned(now, time_step);
            track.angle += track.angular.length() * (now - track.time) * time_step;
            track.position = track.at(now);
            track.time = now;
        }
        let centers = (tracks[a].position, tracks[b].position);
        let pieces = (
            p.at(centers.0, tracks[a].orientation),
            q.at(centers.1, tracks[b].orientation),
        );
        let Some(normal) = collide(
            solids,
            (a, b),
            pieces,
            centers,
            (radii, gained),
            forced,
            (now, time_step),
            (p.part, q.part),
            gaps,
            log,
        ) else {
            continue;
        };

        for body in [a, b] {
            if solids[body].angular != tracks[body].angular {
                tracks[body].angular = solids[body].angular;
                tracks[body].rotated = true;
            }
        }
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
                    queue.extend(
                        predict(items, &tracks, (radii, time_step), &resting, pair, now)
                            .map(Reverse),
                    );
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
            if track.rotated && !track.arrested {
                solid.turned = Some(track.turned(1.0, time_step));
            }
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
/// l'écart au plus ». Les rebonds de ce groupe sont perdus pour ce pas. Un
/// blocage qui dure repart des impulsions du pas précédent.
#[allow(clippy::too_many_arguments)]
fn unjam(
    items: &[Item<'_>],
    solids: &mut [Solid],
    jam: &Jam,
    before: &[(DVec3, DVec3)],
    time_step: f64,
    previous: &Impulses,
    gaps: &mut Gaps,
    log: &mut Log,
) -> (Impulses, bool) {
    let mut grouped = jam.arrested.clone();
    if !grouped.contains(&true) {
        return (Impulses::new(), true);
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
            // Les chocs du balayage sont oubliés : la rotation reprend du début.
            solid.turned = None;
        }
    }

    let mut constraints: Vec<Constraint> = Vec::new();
    let mut owners: Vec<Key> = Vec::new();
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
                let bounds = item.bounds;
                bounds.swept(solid.start, reach, 1e-6 * bounds.size().min(1.0))
            })
            .collect();
        let old = constraints.len();
        let mut added = false;
        let pairs = candidates(items, solids, &boxes);
        gaps.prepare(
            pairs
                .iter()
                .filter(|&&(first, second)| {
                    (moved[items[first].body] || moved[items[second].body])
                        && !known.contains(&(first, second))
                })
                .map(|&pair| at_start(items, solids, pair)),
        );
        for &(first, second) in &pairs {
            let (p, q) = (items[first], items[second]);
            if !(moved[p.body] || moved[q.body]) || !known.insert((first, second)) {
                continue;
            }
            let (a, b) = (&solids[p.body], &solids[q.body]);
            let centers = (a.start, b.start);
            let (on_a, on_b) = (p.at(a.start, a.orientation), q.at(b.start, b.orientation));
            let Some(found) = gaps
                .gap(on_a, on_b)
                .and_then(|gap| manifold(gap, on_a, on_b, f64::INFINITY))
            else {
                continue;
            };
            added = true;
            let key = [a.id, p.part, b.id, q.part];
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
                if let Some((push, drag)) = recall(previous, &key, &c, (p, q)) {
                    (c.push, c.drag) = (push, drag);
                }
                constraints.push(c);
                owners.push(key);
            }
        }
        if !added {
            break;
        }
        // Les contraintes déjà résolues ont déjà reçu leurs impulsions.
        for c in &constraints[old..] {
            c.apply(solids, c.normal * c.push + c.drag);
        }
        let fastest = solids
            .iter()
            .map(|s| s.velocity.length())
            .fold(0.0, f64::max);
        let speed = fastest.max(1.0);
        residual = iterate_useful(
            gaps.compute(),
            solids,
            &mut constraints,
            JAM_ACCURACY * speed,
            ITERATIONS,
        ) / speed;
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
    let mut kept = Impulses::new();
    for (c, key) in constraints.iter().zip(owners) {
        if c.push > 0.0 {
            kept.entry(key).or_default().push((c.arm_a, c.push, c.drag));
        }
    }
    (kept, residual <= 1e-3)
}

/// Écarte les recouvrements restants en **translation** seule, sans changer les
/// vitesses. Tourner un corps ici changerait son énergie de rotation. Retourne
/// `false` s'il en reste.
pub(crate) fn separate(solids: &mut [Solid], effort: Effort, gaps: &mut Gaps) -> bool {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let items = pieces(solids, &colliders);
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let bounds = item.bounds;
            bounds.swept(solid.end, solid.end, 0.1 * bounds.size().min(1.0))
        })
        .collect();
    let pairs = candidates(&items, solids, &boxes);
    // Nombre de déplacements de chaque corps, et celui qu'avaient les deux
    // corps d'une paire quand elle a été trouvée sans recouvrement : tant
    // qu'aucun n'a bougé, la tester de nouveau donnerait la même réponse.
    let mut moves = vec![0_u32; solids.len()];
    let mut cleared: Vec<Option<(u32, u32)>> = vec![None; pairs.len()];
    for _ in 0..effort.separations {
        gaps.prepare(
            pairs
                .iter()
                .zip(&cleared)
                .filter_map(|(&(first, second), seen)| {
                    let (p, q) = (items[first], items[second]);
                    let (a, b) = (&solids[p.body], &solids[q.body]);
                    let stale = *seen != Some((moves[p.body], moves[q.body]));
                    let near = p
                        .bounds
                        .swept(a.end, a.end, 0.0)
                        .overlaps(&q.bounds.swept(b.end, b.end, 0.0));
                    (stale && near)
                        .then(|| (p.at(a.end, a.orientation), q.at(b.end, b.orientation)))
                }),
        );
        let mut clear = true;
        for (&(first, second), seen) in pairs.iter().zip(&mut cleared) {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (p.body, q.body);
            if *seen == Some((moves[a], moves[b])) {
                continue;
            }
            // Des boîtes disjointes n'ont pas de recouvrement à écarter.
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, 0.0)
            };
            if !place(&p).overlaps(&place(&q)) {
                *seen = Some((moves[a], moves[b]));
                continue;
            }
            let Some(gap) = gaps.gap(
                p.at(solids[a].end, solids[a].orientation),
                q.at(solids[b].end, solids[b].orientation),
            ) else {
                continue;
            };
            if gap.distance < -effort.slop * geometry::scale(p.size, q.size) {
                clear = false;
                let inverse = solids[a].inverse_mass + solids[b].inverse_mass;
                let correction = gap.normal * (-gap.distance / inverse);
                let (to_a, to_b) = (
                    correction * solids[a].inverse_mass,
                    correction * solids[b].inverse_mass,
                );
                solids[a].end += to_a;
                solids[b].end -= to_b;
                moves[a] += u32::from(to_a != DVec3::ZERO);
                moves[b] += u32::from(to_b != DVec3::ZERO);
            } else {
                *seen = Some((moves[a], moves[b]));
            }
        }
        if clear {
            return true;
        }
    }
    false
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
        let split = one.split(owner, groups.len());
        for (a, b) in taken.iter().zip(&split) {
            assert_eq!(a.resting, b.resting);
            assert_eq!(a.jammed, b.jammed);
        }
        assert_eq!(full.resting, one.resting);
        assert_eq!(full.jammed, one.jammed);
        assert!(taken.iter().any(|c| !c.resting.is_empty()));
    }
}
