//! Mise en sommeil : des corps immobiles cessent d'être calculés.
//! Voir `.agents/knowledge/physics/mechanics/sleeping.md`.
//!
//! Les corps qui se touchent s'endorment et se réveillent **ensemble**, quand
//! chacun est immobile **et tenu autour de son centre de masse**. Un
//! groupe endormi se comporte comme un décor fixe, et ses impulsions d'appui
//! sont redonnées à chaque pas : ceux qui lisent les efforts voient toujours
//! son poids. C'est une approximation, désactivée par défaut.

use std::collections::{BTreeMap, BTreeSet};

use glam::{DQuat, DVec2, DVec3};

use crate::contact::{self, Cache, Collider, ContactImpulse};
use crate::geometry::Bounds;
use crate::mass::convex_polygon;
use crate::memo::Gaps;
use crate::{BodyId, Shape};

/// Vitesse sous laquelle un corps peut s'endormir, en m/s (rotation comprise,
/// ramenée au point le plus éloigné).
const SPEED: f64 = 0.02;
/// Déplacement toléré pendant toute la durée d'observation, en m.
const DRIFT: f64 = 1e-3;
/// Durée d'immobilité avant le sommeil, en s.
const TIME: f64 = 0.5;
/// Distance sous laquelle deux corps se touchent pour le sommeil, en m.
const MARGIN: f64 = 5e-3;
/// Le centre de masse doit être au moins à cette distance à l'intérieur du
/// polygone des points de contact, en m.
const INSIDE: f64 = 1e-3;

/// Corps tel que le sommeil le regarde.
#[derive(Clone)]
pub(crate) struct Placed {
    pub(crate) id: BodyId,
    pub(crate) collider: Collider,
    pub(crate) position: DVec3,
    pub(crate) orientation: DQuat,
}

impl Placed {
    fn shape(&self) -> &dyn Shape {
        self.collider.shape()
    }

    fn bounds(&self) -> Bounds {
        contact::body_bounds(self.shape(), self.position, self.orientation)
    }

    fn touches(&self, other: &Self, gaps: &mut Gaps) -> bool {
        contact::near(
            (self.shape(), self.position, self.orientation),
            (other.shape(), other.position, other.orientation),
            MARGIN,
            gaps,
        )
    }
}

/// Corps éveillé qui va se déplacer pendant le pas.
pub(crate) struct Mover {
    pub(crate) body: Placed,
    /// Position proposée à la fin du pas.
    pub(crate) end: DVec3,
}

/// Corps éveillé à la fin d'un pas.
pub(crate) struct Awake {
    pub(crate) body: Placed,
    pub(crate) velocity: DVec3,
    pub(crate) angular: DVec3,
    /// Faux pour un corps qui ne doit pas dormir.
    pub(crate) may_sleep: bool,
}

#[derive(Debug)]
struct Sleeper {
    collider: Collider,
    position: DVec3,
    orientation: DQuat,
    /// Calculée à l'endormissement : un dormeur ne bouge pas.
    bounds: Bounds,
    group: u64,
}

#[derive(Debug)]
struct Group {
    members: Vec<BodyId>,
    /// Impulsions d'appui du pas d'endormissement, redonnées à chaque pas.
    impulses: Vec<ContactImpulse>,
    /// Départ à chaud rendu au solveur au réveil.
    cache: Cache,
}

/// Depuis quand un corps éveillé est immobile, et où il était alors.
#[derive(Debug)]
struct Still {
    position: DVec3,
    orientation: DQuat,
    time: f64,
}

/// Vrai si `center` est franchement à l'intérieur du polygone des points, vus
/// le long de `up`. Un seul point ou une ligne ne suffisent pas.
fn surrounds(center: DVec3, points: &[DVec3], up: DVec3) -> bool {
    let (u, v) = up.any_orthonormal_pair();
    let flat: Vec<DVec2> = points
        .iter()
        .map(|&p| DVec2::new((p - center).dot(u), (p - center).dot(v)))
        .collect();
    if flat.len() < 3 {
        return false;
    }
    let border = convex_polygon(&flat);
    // Contour direct : l'intérieur est à gauche de chaque arête.
    border.len() >= 3
        && (0..border.len()).all(|i| {
            let from = flat[border[i]];
            let edge = flat[border[(i + 1) % border.len()]] - from;
            let length = edge.length();
            length > 0.0 && edge.perp_dot(-from) / length >= INSIDE
        })
}

/// Corps voisin vu par [`balanced`], avec sa boîte.
struct Near<'a> {
    id: BodyId,
    shape: &'a dyn Shape,
    position: DVec3,
    orientation: DQuat,
    bounds: Bounds,
}

impl<'a> Near<'a> {
    fn of(body: &'a Placed, bounds: Bounds) -> Self {
        Self {
            id: body.id,
            shape: body.shape(),
            position: body.position,
            orientation: body.orientation,
            bounds,
        }
    }
}

/// Vrai si le corps est tenu autour de son centre : vus à la verticale, les
/// points où il touche quelque chose l'encadrent. La verticale est celle des
/// forces de contact qu'il a reçues pendant le pas.
///
/// Écarte un corps posé au ras d'un appui, qui peut encore basculer. Les
/// contacts de côté et du dessus comptent : un débris coincé est bien tenu.
///
/// `total` : somme des impulsions de contact reçues par le corps.
fn balanced<'a>(
    body: &Placed,
    bounds: Bounds,
    around: impl Iterator<Item = Near<'a>>,
    total: DVec3,
    gaps: &mut Gaps,
) -> bool {
    let Some(up) = total.try_normalize() else {
        return false;
    };
    let reach = inflate(bounds, MARGIN);
    let mut points = Vec::new();
    for other in around {
        if other.id == body.id || !reach.overlaps(&other.bounds) {
            continue;
        }
        let found = contact::touching_points(
            (body.shape(), body.position, body.orientation),
            (other.shape, other.position, other.orientation),
            MARGIN,
            gaps,
        );
        points.extend(found);
    }
    surrounds(body.position, &points, up)
}

/// Paires de boîtes qui se recouvrent (tri puis balayage sur `x`, comme les
/// contacts) : `near[i]` liste, dans l'ordre croissant, les voisins possibles
/// de `i`.
fn neighbours(boxes: &[Bounds]) -> Vec<Vec<usize>> {
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| boxes[a].min.x.total_cmp(&boxes[b].min.x));
    let mut near = vec![Vec::new(); boxes.len()];
    for (rank, &first) in order.iter().enumerate() {
        for &second in &order[rank + 1..] {
            if boxes[second].min.x > boxes[first].max.x {
                break;
            }
            if boxes[first].overlaps(&boxes[second]) {
                near[first].push(second);
                near[second].push(first);
            }
        }
    }
    for list in &mut near {
        list.sort_unstable();
    }
    near
}

#[derive(Debug, Default)]
pub(crate) struct Sleeping {
    still: BTreeMap<BodyId, Still>,
    sleepers: BTreeMap<BodyId, Sleeper>,
    groups: BTreeMap<u64, Group>,
    next: u64,
    /// Impulsions de tous les groupes, dans l'ordre des groupes : refaites quand
    /// un groupe s'endort ou se réveille, pas à chaque pas.
    gathered: Option<Vec<ContactImpulse>>,
}

fn inflate(bounds: Bounds, margin: f64) -> Bounds {
    bounds.swept(DVec3::ZERO, DVec3::ZERO, margin)
}

impl Sleeping {
    pub(crate) fn is_asleep(&self, id: BodyId) -> bool {
        self.sleepers.contains_key(&id)
    }

    pub(crate) fn count(&self) -> usize {
        self.sleepers.len()
    }

    /// Impulsions d'appui des groupes endormis.
    pub(crate) fn impulses(&mut self) -> &[ContactImpulse] {
        let groups = &self.groups;
        self.gathered.get_or_insert_with(|| {
            groups
                .values()
                .flat_map(|group| group.impulses.iter().copied())
                .collect()
        })
    }

    /// Comme [`Self::impulses`], sans mémoriser le résultat : pour un aperçu qui ne
    /// doit rien modifier.
    pub(crate) fn impulses_copy(&self) -> Vec<ContactImpulse> {
        self.groups
            .values()
            .flat_map(|group| group.impulses.iter().copied())
            .collect()
    }

    fn wake_group(&mut self, number: u64, cache: &mut Cache) -> Vec<Placed> {
        let Some(group) = self.groups.remove(&number) else {
            return Vec::new();
        };
        self.gathered = None;
        cache.put(group.cache);
        group
            .members
            .into_iter()
            .filter_map(|id| {
                let sleeper = self.sleepers.remove(&id)?;
                Some(Placed {
                    id,
                    collider: sleeper.collider,
                    position: sleeper.position,
                    orientation: sleeper.orientation,
                })
            })
            .collect()
    }

    /// Réveille le groupe de ce corps et remet son immobilité à zéro.
    pub(crate) fn wake(&mut self, id: BodyId, cache: &mut Cache) {
        self.still.remove(&id);
        if let Some(group) = self.sleepers.get(&id).map(|s| s.group) {
            self.wake_group(group, cache);
        }
    }

    pub(crate) fn wake_all(&mut self, cache: &mut Cache) {
        self.still.clear();
        while let Some(&number) = self.groups.keys().next() {
            self.wake_group(number, cache);
        }
    }

    /// Avant le retrait d'un corps, mobile ou fixe : réveille son groupe et
    /// ceux qui s'appuyaient sur lui.
    pub(crate) fn remove(&mut self, id: BodyId, cache: &mut Cache) {
        let touched: Vec<u64> = self
            .groups
            .iter()
            .filter(|(_, group)| {
                group.members.contains(&id)
                    || group
                        .impulses
                        .iter()
                        .any(|i| i.body == id || i.other.0 == id)
            })
            .map(|(&number, _)| number)
            .collect();
        for number in touched {
            self.wake_group(number, cache);
        }
        self.still.remove(&id);
    }

    /// Avant la résolution : réveille ce que les corps en mouvement vont
    /// atteindre, de proche en proche. Retourne les corps réveillés.
    pub(crate) fn disturb(
        &mut self,
        movers: &[Mover],
        cache: &mut Cache,
        gaps: &mut Gaps,
    ) -> Vec<BodyId> {
        let mut woken = Vec::new();
        // Chaque perturbateur, la boîte qu'il balaie et sa portée pendant le pas.
        let mut queue: Vec<(Placed, Bounds, f64)> = movers
            .iter()
            .map(|mover| {
                let from = mover.body.position;
                let bounds =
                    contact::body_bounds(mover.body.shape(), DVec3::ZERO, mover.body.orientation)
                        .swept(from, mover.end, 0.0);
                (mover.body.clone(), bounds, (mover.end - from).length())
            })
            .collect();
        while let Some((body, bounds, reach)) = queue.pop() {
            if self.groups.is_empty() {
                break;
            }
            let around = inflate(bounds, reach + MARGIN);
            let reached: BTreeSet<u64> = self
                .sleepers
                .iter()
                .filter(|&(&id, sleeper)| {
                    around.overlaps(&sleeper.bounds) && {
                        let other = Placed {
                            id,
                            collider: sleeper.collider.clone(),
                            position: sleeper.position,
                            orientation: sleeper.orientation,
                        };
                        reach > MARGIN || body.touches(&other, gaps)
                    }
                })
                .map(|(_, sleeper)| sleeper.group)
                .collect();
            for number in reached {
                for body in self.wake_group(number, cache) {
                    woken.push(body.id);
                    // Le choc se transmet avec la même portée.
                    let bounds = body.bounds();
                    queue.push((body, bounds, reach));
                }
            }
        }
        woken
    }

    /// Dormeurs assez proches d'un corps en mouvement pour compter comme
    /// obstacles pendant ce pas.
    pub(crate) fn obstacles(&self, movers: &[Mover]) -> Vec<(BodyId, DVec3, DQuat, Collider)> {
        let reach = movers
            .iter()
            .map(|m| (m.end - m.body.position).length())
            .fold(0.0, f64::max);
        let swept: Vec<Bounds> = movers
            .iter()
            .map(|m| {
                contact::body_bounds(m.body.shape(), DVec3::ZERO, m.body.orientation).swept(
                    m.body.position,
                    m.end,
                    2.0 * reach + MARGIN,
                )
            })
            .collect();
        self.sleepers
            .iter()
            .filter(|(_, sleeper)| swept.iter().any(|b| b.overlaps(&sleeper.bounds)))
            .map(|(&id, s)| (id, s.position, s.orientation, s.collider.clone()))
            .collect()
    }

    /// Après un pas : met à jour les immobilités et endort les groupes dont tous
    /// les corps sont immobiles depuis assez longtemps et en équilibre. `fixed`
    /// est le décor fixe. Retourne les endormis.
    pub(crate) fn settle(
        &mut self,
        awake: &[Awake],
        fixed: &[Placed],
        impulses: &[ContactImpulse],
        time_step: f64,
        cache: &mut Cache,
        gaps: &mut Gaps,
    ) -> Vec<BodyId> {
        let mut ready = Vec::with_capacity(awake.len());
        for item in awake {
            let body = &item.body;
            let radius = contact::body_radius(body.shape());
            let fresh = || Still {
                position: body.position,
                orientation: body.orientation,
                time: 0.0,
            };
            let still = self.still.entry(body.id).or_insert_with(fresh);
            let moved = (body.position - still.position).length()
                + body.orientation.angle_between(still.orientation) * radius;
            let speed = item.velocity.length() + item.angular.length() * radius;
            if moved > DRIFT || speed > SPEED {
                *still = fresh();
            } else {
                still.time += time_step;
            }
            ready.push(item.may_sleep && still.time >= TIME);
        }
        if !ready.contains(&true) {
            return Vec::new();
        }

        // Un corps s'appuie sur quelque chose et n'a subi aucun choc.
        let mut supported = BTreeSet::new();
        let mut struck = BTreeSet::new();
        for impulse in impulses {
            for id in [impulse.body, impulse.other.0] {
                supported.insert(id);
                if impulse.impact {
                    struck.insert(id);
                }
            }
        }

        let bounds: Vec<Bounds> = awake.iter().map(|a| a.body.bounds()).collect();
        let fixed_bounds: Vec<Bounds> = fixed.iter().map(Placed::bounds).collect();
        // Voisins possibles, une fois pour tout l'appel : éveillés (`0..n`), décor
        // fixe, puis dormeurs d'avant l'appel (dans l'ordre des identifiants).
        // Boîtes élargies de `MARGIN` : un sur-ensemble des paires que les
        // tests ci-dessous retiennent ; ces tests et leur ordre sont ceux d'un
        // parcours de tous les corps, donc les résultats aussi.
        let (n, f) = (awake.len(), fixed.len());
        let sleeping: Vec<(BodyId, &Sleeper)> =
            self.sleepers.iter().map(|(&id, s)| (id, s)).collect();
        let boxes: Vec<Bounds> = bounds
            .iter()
            .chain(&fixed_bounds)
            .chain(sleeping.iter().map(|(_, s)| &s.bounds))
            .map(|&b| inflate(b, MARGIN))
            .collect();
        let near = neighbours(&boxes);
        // Impulsions reçues par chaque corps, additionnées dans l'ordre du pas.
        let mut received: BTreeMap<BodyId, DVec3> = BTreeMap::new();
        for impulse in impulses {
            *received.entry(impulse.body).or_insert(DVec3::ZERO) += impulse.impulse;
        }
        // Rang dans le groupe en cours, et éveillés endormis pendant cet appel.
        let mut rank: Vec<Option<usize>> = vec![None; n];
        let mut slept = vec![false; n];
        let mut seen = vec![false; n];
        let mut asleep = Vec::new();
        // Nouveaux dormeurs, rangés après le parcours (qui lit les anciens), et
        // groupes endormis par cet appel.
        let mut fresh = Vec::new();
        let mut done: Vec<(u64, Vec<BodyId>)> = Vec::new();
        for first in 0..n {
            if seen[first] || !ready[first] {
                continue;
            }
            // Tous les éveillés reliés au premier par des contacts.
            seen[first] = true;
            let mut group = vec![first];
            let mut index = 0;
            let mut whole = true;
            while index < group.len() {
                let current = group[index];
                let id = awake[current].body.id;
                whole &= ready[current] && supported.contains(&id) && !struck.contains(&id);
                let around = inflate(bounds[current], MARGIN);
                for &other in near[current].iter().take_while(|&&other| other < n) {
                    if !seen[other]
                        && around.overlaps(&bounds[other])
                        && awake[current].body.touches(&awake[other].body, gaps)
                    {
                        seen[other] = true;
                        group.push(other);
                    }
                }
                index += 1;
            }
            if !whole {
                continue;
            }
            for (position, &member) in group.iter().enumerate() {
                rank[member] = Some(position);
            }
            let stable = group.iter().all(|&i| {
                // Dans l'ordre : le groupe, le décor fixe, puis tous les dormeurs
                // par identifiant (ceux d'avant l'appel et ceux qu'il a endormis).
                let mut members: Vec<usize> = near[i]
                    .iter()
                    .copied()
                    .take_while(|&j| j < n)
                    .filter(|&j| rank[j].is_some())
                    .collect();
                members.sort_by_key(|&j| rank[j]);
                let mut asleep_near: Vec<Near> = near[i]
                    .iter()
                    .filter_map(|&k| {
                        if k < n {
                            slept[k].then(|| Near::of(&awake[k].body, bounds[k]))
                        } else if k >= n + f {
                            let (id, sleeper) = sleeping[k - n - f];
                            Some(Near {
                                id,
                                shape: sleeper.collider.shape(),
                                position: sleeper.position,
                                orientation: sleeper.orientation,
                                bounds: sleeper.bounds,
                            })
                        } else {
                            None
                        }
                    })
                    .collect();
                asleep_near.sort_by_key(|near| near.id);
                let around = members
                    .into_iter()
                    .map(|j| Near::of(&awake[j].body, bounds[j]))
                    .chain(
                        fixed
                            .iter()
                            .zip(&fixed_bounds)
                            .map(|(b, &bounds)| Near::of(b, bounds)),
                    )
                    .chain(asleep_near);
                let total = received
                    .get(&awake[i].body.id)
                    .copied()
                    .unwrap_or(DVec3::ZERO);
                balanced(&awake[i].body, bounds[i], around, total, gaps)
            });
            for &member in &group {
                rank[member] = None;
            }
            if !stable {
                // Inutile de reposer la question au pas suivant.
                for &i in &group {
                    if let Some(still) = self.still.get_mut(&awake[i].body.id) {
                        still.time = 0.0;
                    }
                }
                continue;
            }
            let members: Vec<BodyId> = group.iter().map(|&i| awake[i].body.id).collect();
            let number = self.next;
            self.next += 1;
            for &i in &group {
                let body = &awake[i].body;
                slept[i] = true;
                self.still.remove(&body.id);
                fresh.push((
                    body.id,
                    Sleeper {
                        collider: body.collider.clone(),
                        position: body.position,
                        orientation: body.orientation,
                        bounds: bounds[i],
                        group: number,
                    },
                ));
            }
            asleep.extend(members.iter().copied());
            done.push((number, members));
        }
        self.sleepers.extend(fresh);
        // Impulsions et départ à chaud des groupes endormis, en un passage : une
        // impulsion va à chaque groupe qui contient l'un de ses corps, une entrée
        // du départ à chaud au premier groupe endormi qui en contient un.
        let owner: BTreeMap<BodyId, usize> = done
            .iter()
            .enumerate()
            .flat_map(|(rank, (_, members))| members.iter().map(move |&id| (id, rank)))
            .collect();
        let mut kept: Vec<Vec<ContactImpulse>> = vec![Vec::new(); done.len()];
        for impulse in impulses {
            let a = owner.get(&impulse.body).copied();
            let b = owner.get(&impulse.other.0).copied();
            if let Some(a) = a {
                kept[a].push(*impulse);
            }
            if let Some(b) = b.filter(|&b| Some(b) != a) {
                kept[b].push(*impulse);
            }
        }
        if !done.is_empty() {
            self.gathered = None;
        }
        let caches = cache.split(|id| owner.get(&id).copied(), done.len());
        for (((number, members), impulses), cache) in done.into_iter().zip(kept).zip(caches) {
            self.groups.insert(
                number,
                Group {
                    members,
                    impulses,
                    cache,
                },
            );
        }
        asleep
    }
}
