//! Mise en sommeil : des corps immobiles cessent d'être calculés.
//! Voir `.agents/knowledge/physics/mechanics/sleeping.md`.
//!
//! Les corps qui se touchent s'endorment et se réveillent **ensemble**, quand
//! chacun est immobile **et tenu autour de son centre de masse**. Un
//! groupe endormi se comporte comme un décor fixe, et ses impulsions d'appui
//! sont redonnées à chaque pas : ceux qui lisent les efforts voient toujours
//! son poids. C'est une approximation, désactivée par défaut.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use glam::{DQuat, DVec2, DVec3};

use crate::contact::{self, Cache, Collider, ContactImpulse};
use crate::geometry::Bounds;
use crate::mass::convex_polygon;
use crate::memo::Gaps;
use crate::{BodyId, Shape};

/// Vitesse sous laquelle un corps peut s'endormir, en m/s (rotation comprise,
/// ramenée au point le plus éloigné).
pub(crate) const SPEED: f64 = 0.02;
/// Déplacement toléré pendant toute la durée d'observation, en m.
const DRIFT: f64 = 1e-3;
/// Durée d'immobilité avant le sommeil, en s.
const TIME: f64 = 0.5;
/// Durée d'immobilité au-delà de laquelle un choc entre deux corps immobiles ne
/// les empêche plus de dormir, en s : voir [`Sleeping::settle`].
const CALM: f64 = 2.0 * TIME;
/// Distance sous laquelle deux corps se touchent pour le sommeil, en m.
const MARGIN: f64 = 5e-3;
/// Le centre de masse doit être au moins à cette distance à l'intérieur du
/// polygone des points de contact, en m.
const INSIDE: f64 = 1e-3;
/// Sommeil partiel : écart de charge, relatif au poids de la partie endormie,
/// au-delà duquel elle se réveille.
const LOAD_TOLERANCE: f64 = 0.05;
/// Sommeil partiel : un corps éveillé doit reposer sur la partie endormie, avec
/// une impulsion reçue à moins de 45° de sa direction d'appui (cosinus).
const RESTS_ON: f64 = std::f64::consts::FRAC_1_SQRT_2;
/// Corps au contact léger ([`crate::Simulation::set_light_touch`]) : poussée qu'un corps
/// au repos encaisse sans bouger, relative à son poids. Frottement et assise retiennent
/// bien plus, sauf un corps plus de cent fois plus haut que large.
const RESISTS: f64 = 0.01;
/// Le même, pour un choc : vitesse qu'il pourrait lui donner, en m/s. Sous [`SPEED`].
const SHRUGS_OFF: f64 = 0.5 * SPEED;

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
    /// Poussée qu'il exerce au plus, en N, si son contact est léger.
    pub(crate) touch: Option<f64>,
}

/// Corps éveillé à la fin d'un pas.
pub(crate) struct Awake {
    pub(crate) body: Placed,
    pub(crate) velocity: DVec3,
    pub(crate) angular: DVec3,
    /// Force des champs et des modèles, hors contacts, en N. Lue seulement pour un
    /// corps immobile.
    pub(crate) force: DVec3,
    /// En kg.
    pub(crate) mass: f64,
    /// Faux pour un corps qui ne doit pas dormir.
    pub(crate) may_sleep: bool,
}

/// Corps au contact léger, et la poussée qu'ils exercent au plus, en N.
pub(crate) type Touches = BTreeMap<BodyId, f64>;

/// Vrai si un corps au repos de ce poids (N) ne sent pas cette poussée.
fn resists(weight: f64, push: f64) -> bool {
    push <= RESISTS * weight
}

#[derive(Debug, Clone)]
struct Sleeper {
    collider: Collider,
    position: DVec3,
    orientation: DQuat,
    /// Calculée à l'endormissement : un dormeur ne bouge pas.
    bounds: Bounds,
    /// En N, et en kg.
    weight: f64,
    mass: f64,
    group: u64,
}

#[derive(Debug, Clone)]
struct Group {
    members: Vec<BodyId>,
    /// Impulsions d'appui du pas d'endormissement, redonnées à chaque pas.
    impulses: Vec<ContactImpulse>,
    /// Départ à chaud rendu au solveur au réveil.
    cache: Cache,
    /// Pour une partie d'un tas endormie seule : la charge que les corps restés
    /// éveillés lui appliquent.
    load: Option<Load>,
}

/// Charge des corps éveillés sur une partie endormie, à l'endormissement.
#[derive(Debug, Clone)]
struct Load {
    /// Somme des impulsions reçues des corps éveillés, en N·s.
    expected: DVec3,
    /// Écart toléré sur cette somme, en N·s.
    tolerance: f64,
    /// Corps éveillés qui la touchaient.
    outsiders: Vec<BodyId>,
}

/// Depuis quand un corps éveillé est immobile, et où il était alors.
#[derive(Debug, Clone)]
struct Still {
    position: DVec3,
    orientation: DQuat,
    time: f64,
}

/// Vrai si un corps au repos encaisse ces impulsions : la somme des appuis, puis celle
/// des chocs.
fn unmoved([push, shock]: [DVec3; 2], (weight, mass): (f64, f64), time_step: f64) -> bool {
    resists(weight, push.length() / time_step) && shock.length() <= SHRUGS_OFF * mass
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
/// points où il touche quelque chose l'encadrent. La verticale est opposée à
/// `force`, que les contacts équilibrent exactement chez un corps immobile. Leur
/// somme calculée, elle, peut pencher : dans une haute pile mal convergée, un
/// écart de 2° déplaçait de 50 cm le centre d'une pièce de 34 m.
///
/// Écarte un corps posé au ras d'un appui, qui peut encore basculer. Les
/// contacts de côté et du dessus comptent : un débris coincé est bien tenu.
///
/// `total` : somme des impulsions de contact reçues par le corps, qui donne la
/// verticale si rien d'autre n'agit sur lui.
fn balanced<'a>(
    body: &Placed,
    bounds: Bounds,
    around: impl Iterator<Item = Near<'a>>,
    (force, total): (DVec3, DVec3),
    gaps: &mut Gaps,
) -> bool {
    // Sans contact qui le porte, il n'est pas tenu.
    let Some(held) = total.try_normalize() else {
        return false;
    };
    let up = (-force).try_normalize().unwrap_or(held);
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

/// Groupes réveillés par [`Sleeping::disturb`], gardés pour être rendormis si le
/// pas échoue.
#[derive(Debug, Default)]
pub(crate) struct Woken {
    groups: Vec<WokenGroup>,
}

/// Numéro d'un groupe réveillé, le groupe et ses dormeurs.
type WokenGroup = (u64, Group, Vec<(BodyId, Sleeper)>);

impl Woken {
    /// Corps réveillés, dans l'ordre du réveil.
    pub(crate) fn ids(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.groups
            .iter()
            .flat_map(|(_, _, sleepers)| sleepers.iter().map(|(id, _)| *id))
    }
}

/// Les dormeurs et leurs groupes ne changent que lorsqu'un groupe s'endort ou se
/// réveille : ils sont partagés (`Arc`) et copiés seulement à l'écriture, pour
/// qu'un point de sauvegarde ([`crate::Checkpoint`]) ne les recopie pas à chaque pas.
#[derive(Debug, Default)]
pub(crate) struct Sleeping {
    still: BTreeMap<BodyId, Still>,
    sleepers: Arc<BTreeMap<BodyId, Sleeper>>,
    groups: Arc<BTreeMap<u64, Group>>,
    next: u64,
    /// Impulsions de tous les groupes, dans l'ordre des groupes : refaites quand
    /// un groupe s'endort ou se réveille, pas à chaque pas.
    gathered: Option<Vec<ContactImpulse>>,
    /// Sommeil partiel ([`crate::Simulation::use_partial_sleeping`]).
    pub(crate) partial: bool,
}

impl Clone for Sleeping {
    /// Les impulsions rassemblées ne sont pas copiées : elles se refont à la
    /// demande, aux mêmes bits.
    fn clone(&self) -> Self {
        Self {
            still: self.still.clone(),
            sleepers: Arc::clone(&self.sleepers),
            groups: Arc::clone(&self.groups),
            next: self.next,
            gathered: None,
            partial: self.partial,
        }
    }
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

    /// Comme [`Self::impulses`], sans mémoriser le résultat et sans les groupes
    /// `woken` : pour un aperçu qui ne doit rien modifier.
    pub(crate) fn impulses_copy(&self, woken: &[u64]) -> Vec<ContactImpulse> {
        self.groups
            .iter()
            .filter(|(number, _)| !woken.contains(number))
            .flat_map(|(_, group)| group.impulses.iter().copied())
            .collect()
    }

    /// Membres encore endormis de ces groupes, dans l'ordre où
    /// [`Self::disturb`] les réveillerait.
    pub(crate) fn members(&self, groups: &[u64]) -> Vec<BodyId> {
        groups
            .iter()
            .filter_map(|number| self.groups.get(number))
            .flat_map(|group| group.members.iter().copied())
            .filter(|id| self.sleepers.contains_key(id))
            .collect()
    }

    /// Départ à chaud que le réveil de ces groupes rendrait au solveur, ajouté à
    /// `cache`, sans les réveiller.
    pub(crate) fn warm_cache(&self, groups: &[u64], cache: &Cache) -> Cache {
        let mut warm = cache.clone();
        for number in groups {
            if let Some(group) = self.groups.get(number) {
                warm.put(group.cache.clone());
            }
        }
        warm
    }

    fn wake_group(&mut self, number: u64, cache: &mut Cache) -> Vec<Placed> {
        let Some(group) = Arc::make_mut(&mut self.groups).remove(&number) else {
            return Vec::new();
        };
        self.gathered = None;
        cache.put(group.cache);
        group
            .members
            .into_iter()
            .filter_map(|id| {
                let sleeper = Arc::make_mut(&mut self.sleepers).remove(&id)?;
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
                    || group
                        .load
                        .as_ref()
                        .is_some_and(|load| load.outsiders.contains(&id))
            })
            .map(|(&number, _)| number)
            .collect();
        for number in touched {
            self.wake_group(number, cache);
        }
        self.still.remove(&id);
    }

    /// Avant la résolution : réveille ce que les corps en mouvement vont
    /// atteindre, de proche en proche. Retourne de quoi les rendormir
    /// ([`Self::undo`]) si le pas échoue.
    pub(crate) fn disturb(
        &mut self,
        movers: &[Mover],
        cache: &mut Cache,
        gaps: &mut Gaps,
    ) -> Woken {
        let mut woken = Woken::default();
        for number in self.reached(movers, gaps) {
            let Some(group) = Arc::make_mut(&mut self.groups).remove(&number) else {
                continue;
            };
            self.gathered = None;
            cache.put(group.cache.clone());
            let sleepers = group
                .members
                .iter()
                .filter_map(|&id| Some((id, Arc::make_mut(&mut self.sleepers).remove(&id)?)))
                .collect();
            woken.groups.push((number, group, sleepers));
        }
        woken
    }

    /// Rendort exactement ce que [`Self::disturb`] a réveillé, et retire de
    /// `cache` le départ à chaud qu'il y avait mis.
    pub(crate) fn undo(&mut self, woken: Woken, cache: &mut Cache) {
        for (number, group, sleepers) in woken.groups {
            cache.forget(&group.cache);
            Arc::make_mut(&mut self.sleepers).extend(sleepers);
            Arc::make_mut(&mut self.groups).insert(number, group);
        }
        self.gathered = None;
    }

    /// Groupes que [`Self::disturb`] réveillerait, dans son ordre, sans rien
    /// réveiller (la mémoire des écarts seule peut se remplir).
    pub(crate) fn reached(&self, movers: &[Mover], gaps: &mut Gaps) -> Vec<u64> {
        let mut order = Vec::new();
        let mut gone = BTreeSet::new();
        // Chaque perturbateur, la boîte qu'il balaie et sa portée pendant le pas.
        let mut queue: Vec<(Placed, Bounds, f64, Option<f64>)> = movers
            .iter()
            .map(|mover| {
                let from = mover.body.position;
                let bounds =
                    contact::body_bounds(mover.body.shape(), DVec3::ZERO, mover.body.orientation)
                        .swept(from, mover.end, 0.0);
                let reach = (mover.end - from).length();
                (mover.body.clone(), bounds, reach, mover.touch)
            })
            .collect();
        while let Some((body, bounds, reach, push)) = queue.pop() {
            if gone.len() == self.groups.len() {
                break;
            }
            let around = inflate(bounds, reach + MARGIN);
            let reached: BTreeSet<u64> = self
                .sleepers
                .iter()
                .filter(|(_, sleeper)| !gone.contains(&sleeper.group))
                // Un contact léger ne réveille qu'après coup, s'il est trop fort.
                .filter(|(_, sleeper)| !push.is_some_and(|push| resists(sleeper.weight, push)))
                .filter(|&(&id, sleeper)| {
                    // Une partie endormie est touchée par les corps restés
                    // éveillés : seule sa charge la réveille (`check_loads`).
                    let touch = self.groups[&sleeper.group].load.is_none();
                    around.overlaps(&sleeper.bounds) && {
                        let other = Placed {
                            id,
                            collider: sleeper.collider.clone(),
                            position: sleeper.position,
                            orientation: sleeper.orientation,
                        };
                        reach > MARGIN || (touch && body.touches(&other, gaps))
                    }
                })
                .map(|(_, sleeper)| sleeper.group)
                .collect();
            for number in reached {
                gone.insert(number);
                order.push(number);
                for &id in &self.groups[&number].members {
                    let Some(sleeper) = self.sleepers.get(&id) else {
                        continue;
                    };
                    let body = Placed {
                        id,
                        collider: sleeper.collider.clone(),
                        position: sleeper.position,
                        orientation: sleeper.orientation,
                    };
                    // Le choc se transmet avec la même portée.
                    let bounds = body.bounds();
                    queue.push((body, bounds, reach, None));
                }
            }
        }
        order
    }

    /// Après la résolution : réveille ce qu'un corps au contact léger a poussé ou heurté
    /// plus fort que ce qu'un corps au repos encaisse. Retourne les réveillés.
    pub(crate) fn check_touches(
        &mut self,
        impulses: &[ContactImpulse],
        touches: &Touches,
        time_step: f64,
        cache: &mut Cache,
    ) -> Vec<BodyId> {
        if touches.is_empty() || self.groups.is_empty() {
            return Vec::new();
        }
        let mut received: BTreeMap<BodyId, [DVec3; 2]> = BTreeMap::new();
        for impulse in impulses {
            if touches.contains_key(&impulse.other.0) && self.sleepers.contains_key(&impulse.body) {
                let sums = received.entry(impulse.body).or_default();
                sums[usize::from(impulse.impact)] += impulse.impulse;
            }
        }
        let mut woken = Vec::new();
        for (id, sums) in received {
            let Some(sleeper) = self.sleepers.get(&id) else {
                continue;
            };
            if !unmoved(sums, (sleeper.weight, sleeper.mass), time_step) {
                let group = sleeper.group;
                woken.extend(self.wake_group(group, cache).into_iter().map(|b| b.id));
            }
        }
        woken
    }

    /// Après la résolution, sommeil partiel : réveille les parties endormies
    /// dont la charge par les corps éveillés (impulsions du pas, `impulses`) a
    /// changé de plus que la tolérance, ou qui ont reçu un choc. Retourne les
    /// réveillés.
    pub(crate) fn check_loads(
        &mut self,
        impulses: &[ContactImpulse],
        cache: &mut Cache,
    ) -> Vec<BodyId> {
        if !self.groups.values().any(|group| group.load.is_some()) {
            return Vec::new();
        }
        // Seuls les corps éveillés sont résolus : un dormeur ne reçoit que
        // leurs impulsions.
        let mut live: BTreeMap<u64, (DVec3, bool)> = BTreeMap::new();
        for impulse in impulses {
            if let Some(sleeper) = self.sleepers.get(&impulse.body) {
                let entry = live.entry(sleeper.group).or_insert((DVec3::ZERO, false));
                entry.0 += impulse.impulse;
                entry.1 |= impulse.impact;
            }
        }
        let changed: Vec<u64> = self
            .groups
            .iter()
            .filter_map(|(&number, group)| {
                let load = group.load.as_ref()?;
                let (sum, impact) = live.get(&number).copied().unwrap_or((DVec3::ZERO, false));
                (impact || (sum - load.expected).length() > load.tolerance).then_some(number)
            })
            .collect();
        let mut woken = Vec::new();
        for number in changed {
            woken.extend(self.wake_group(number, cache).into_iter().map(|b| b.id));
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
        (touches, time_step): (&Touches, f64),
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

        // Un contact léger ne compte pas : ni appui, ni choc, ni lien entre les corps,
        // tant que celui qui le reçoit l'encaisse.
        let mut pressed: BTreeMap<BodyId, [DVec3; 2]> = BTreeMap::new();
        for impulse in impulses.iter().filter(|_| !touches.is_empty()) {
            if touches.contains_key(&impulse.other.0) {
                let sums = pressed.entry(impulse.body).or_default();
                sums[usize::from(impulse.impact)] += impulse.impulse;
            }
        }
        let steady: BTreeMap<BodyId, f64> = awake
            .iter()
            .filter(|_| !touches.is_empty())
            .map(|item| (item.body.id, item.force.length(), item.mass))
            .filter(|&(id, weight, mass)| {
                let sums = pressed.get(&id).copied().unwrap_or_default();
                unmoved(sums, (weight, mass), time_step)
            })
            .map(|(id, weight, _)| (id, weight))
            .collect();
        let light = |a: BodyId, b: BodyId| {
            let ignores = |body: &BodyId, toucher: &BodyId| {
                touches.get(toucher).is_some_and(|&push| {
                    steady
                        .get(body)
                        .is_some_and(|&weight| resists(weight, push))
                })
            };
            !touches.is_empty() && (ignores(&a, &b) || ignores(&b, &a))
        };
        let felt: Vec<ContactImpulse> = impulses
            .iter()
            .filter(|impulse| !light(impulse.body, impulse.other.0))
            .copied()
            .collect();
        let impulses = &felt[..];

        // Un corps s'appuie sur quelque chose et n'a subi aucun choc.
        let mut supported = BTreeSet::new();
        let mut struck = BTreeSet::new();
        // Dans une pile, les appuis laissent un reste de vitesse que la détection
        // continue rattrape comme un choc, à chaque pas. Entre deux corps
        // immobiles depuis longtemps, ce n'en est pas un.
        let moving: BTreeSet<BodyId> = awake
            .iter()
            .map(|item| item.body.id)
            .filter(|id| self.still.get(id).is_none_or(|still| still.time < CALM))
            .collect();
        for impulse in impulses {
            let ends = [impulse.body, impulse.other.0];
            let shock = impulse.impact && ends.iter().any(|id| moving.contains(id));
            for id in ends {
                supported.insert(id);
                if shock {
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
        let mut done: Vec<(u64, Vec<BodyId>, bool)> = Vec::new();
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
                        && !light(id, awake[other].body.id)
                        && around.overlaps(&bounds[other])
                        && awake[current].body.touches(&awake[other].body, gaps)
                    {
                        seen[other] = true;
                        group.push(other);
                    }
                }
                index += 1;
            }
            if !whole && !self.partial {
                continue;
            }
            for (position, &member) in group.iter().enumerate() {
                rank[member] = Some(position);
            }
            let balanced_of = |i: usize, gaps: &mut Gaps| {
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
                balanced(
                    &awake[i].body,
                    bounds[i],
                    around,
                    (awake[i].force, total),
                    gaps,
                )
            };
            let stable = whole && group.iter().all(|&i| balanced_of(i, gaps));
            // Sommeil partiel : les corps immobiles, en équilibre, dont tous les
            // appuis dorment ou sont fixes (de proche en proche, vers le bas).
            let mut part = Vec::new();
            if !stable && self.partial {
                let index: BTreeMap<BodyId, usize> = group
                    .iter()
                    .enumerate()
                    .map(|(k, &i)| (awake[i].body.id, k))
                    .collect();
                let mut keep: Vec<bool> = group
                    .iter()
                    .map(|&i| {
                        let id = awake[i].body.id;
                        ready[i]
                            && supported.contains(&id)
                            && !struck.contains(&id)
                            && balanced_of(i, gaps)
                    })
                    .collect();
                // Un contact compte s'il porte au moins `LOAD_TOLERANCE` de ce que
                // le corps reçoit en tout : un appui au ras d'une arête, presque
                // vide, ne retient rien.
                let counts = |impulse: &ContactImpulse, total: DVec3| {
                    impulse.impulse.length() >= LOAD_TOLERANCE * total.length()
                };
                // Appuis : contacts qui poussent le corps dans le sens de ce
                // qu'il reçoit en tout.
                let leans: Vec<(usize, BodyId)> = impulses
                    .iter()
                    .filter_map(|impulse| {
                        let &k = index.get(&impulse.body)?;
                        let total = received.get(&impulse.body).copied()?;
                        (impulse.impulse.dot(total) > 0.0 && counts(impulse, total))
                            .then_some((k, impulse.other.0))
                    })
                    .collect();
                // Contacts où un corps reçoit l'impulsion d'un membre : vrai s'il
                // repose sur lui. Une partie qu'un éveillé touche autrement (de
                // côté, coincé) verrait sa charge fluctuer : elle ne dort pas.
                let rests: Vec<(usize, BodyId, bool)> = impulses
                    .iter()
                    .filter_map(|impulse| {
                        let &k = index.get(&impulse.other.0)?;
                        let total = received.get(&impulse.body).copied().unwrap_or_default();
                        let on = !counts(impulse, total)
                            || total.try_normalize().is_some_and(|up| {
                                impulse.impulse.dot(up) >= RESTS_ON * impulse.impulse.length()
                            });
                        Some((k, impulse.body, on))
                    })
                    .collect();
                let awake_index: BTreeMap<BodyId, usize> = awake
                    .iter()
                    .enumerate()
                    .map(|(i, a)| (a.body.id, i))
                    .collect();
                let mut changed = true;
                while changed {
                    changed = false;
                    for &(k, other) in &leans {
                        let held = match index.get(&other) {
                            Some(&j) => keep[j],
                            None => awake_index.get(&other).is_none_or(|&i| slept[i]),
                        };
                        if keep[k] && !held {
                            keep[k] = false;
                            changed = true;
                        }
                    }
                    for &(k, other, on) in &rests {
                        let awake_left = match index.get(&other) {
                            Some(&j) => !keep[j],
                            None => awake_index.get(&other).is_some_and(|&i| !slept[i]),
                        };
                        if keep[k] && awake_left && !on {
                            keep[k] = false;
                            changed = true;
                        }
                    }
                }
                part = group
                    .iter()
                    .zip(&keep)
                    .filter_map(|(&i, &kept)| kept.then_some(i))
                    .collect();
            }
            for &member in &group {
                rank[member] = None;
            }
            if !stable {
                // Inutile de reposer la question au pas suivant.
                let frozen: BTreeSet<usize> = part.iter().copied().collect();
                // Un choc peut encore se révéler sans objet, jusqu'à [`CALM`].
                let pending = group
                    .iter()
                    .any(|&i| ready[i] && struck.contains(&awake[i].body.id));
                for &i in &group {
                    if ready[i]
                        && !frozen.contains(&i)
                        && let Some(still) = self.still.get_mut(&awake[i].body.id)
                        && (!pending || still.time >= CALM)
                    {
                        still.time = 0.0;
                    }
                }
                if part.is_empty() {
                    continue;
                }
                group = part;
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
                        weight: awake[i].force.length(),
                        mass: awake[i].mass,
                        group: number,
                    },
                ));
            }
            asleep.extend(members.iter().copied());
            done.push((number, members, !stable));
        }
        if !fresh.is_empty() {
            Arc::make_mut(&mut self.sleepers).extend(fresh);
        }
        // Impulsions et départ à chaud des groupes endormis, en un passage : une
        // impulsion va à chaque groupe qui contient l'un de ses corps, une entrée
        // du départ à chaud au premier groupe endormi qui en contient un.
        let owner: BTreeMap<BodyId, usize> = done
            .iter()
            .enumerate()
            .flat_map(|(rank, (_, members, _))| members.iter().map(move |&id| (id, rank)))
            .collect();
        // Une partie endormie ne garde pas ses contacts avec les corps restés
        // éveillés, recalculés à chaque pas : ils forment sa charge.
        let left: BTreeSet<BodyId> = if done.iter().any(|(_, _, partial)| *partial) {
            (0..n)
                .filter(|&i| !slept[i])
                .map(|i| awake[i].body.id)
                .collect()
        } else {
            touches.keys().copied().collect()
        };
        let mut kept: Vec<Vec<ContactImpulse>> = vec![Vec::new(); done.len()];
        let mut loads: Vec<Option<Load>> = done
            .iter()
            .map(|(_, members, partial)| {
                partial.then(|| Load {
                    expected: DVec3::ZERO,
                    tolerance: LOAD_TOLERANCE
                        * members
                            .iter()
                            .filter_map(|id| received.get(id))
                            .map(|r| r.length())
                            .sum::<f64>(),
                    outsiders: Vec::new(),
                })
            })
            .collect();
        // Gardées comme des appuis : redonné à chaque pas, un choc serait sans fin.
        let resting = impulses.iter().map(|&impulse| ContactImpulse {
            impact: false,
            ..impulse
        });
        for impulse in resting {
            let a = owner.get(&impulse.body).copied();
            let b = owner.get(&impulse.other.0).copied();
            if let Some(a) = a {
                match &mut loads[a] {
                    Some(load) if left.contains(&impulse.other.0) => {
                        load.expected += impulse.impulse;
                        if !load.outsiders.contains(&impulse.other.0) {
                            load.outsiders.push(impulse.other.0);
                        }
                    }
                    _ => kept[a].push(impulse),
                }
            }
            if let Some(b) = b.filter(|&b| Some(b) != a)
                && !(loads[b].is_some() && left.contains(&impulse.body))
            {
                kept[b].push(impulse);
            }
        }
        if !done.is_empty() {
            self.gathered = None;
        }
        // Le départ à chaud des contacts avec les corps restés éveillés reste au
        // solveur.
        let caches = cache.split(
            |id| owner.get(&id).copied(),
            |id| left.contains(&id),
            done.len(),
        );
        for ((((number, members, _), impulses), cache), load) in
            done.into_iter().zip(kept).zip(caches).zip(loads)
        {
            Arc::make_mut(&mut self.groups).insert(
                number,
                Group {
                    members,
                    impulses,
                    cache,
                    load,
                },
            );
        }
        asleep
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Cuboid, Plane};

    const H: f64 = 0.01;

    fn solid(rank: usize, shape: Arc<dyn Shape>, height: f64) -> Placed {
        Placed {
            id: BodyId::from_index(rank),
            collider: Collider::new(shape, 0.0).unwrap(),
            position: DVec3::Z * height,
            orientation: DQuat::IDENTITY,
        }
    }

    /// Colonne de 1 × 1 × 40 m, immobile sur le sol, qui reçoit à chaque pas ce
    /// contact ; `striker` : vitesse d'un second corps, qui la frappe. Retourne
    /// l'instant où elle s'endort, sur 3 s.
    fn sleeps_at(impulse: DVec3, impact: bool, striker: Option<f64>) -> Option<f64> {
        let floor = solid(9, Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0);
        let item = |body, velocity| Awake {
            body,
            velocity,
            angular: DVec3::ZERO,
            force: DVec3::NEG_Z * 100.0,
            mass: 10.0,
            may_sleep: true,
        };
        let column = Cuboid::new(DVec3::new(0.5, 0.5, 20.0)).unwrap();
        let mut awake = vec![item(solid(0, Arc::new(column), 20.0), DVec3::ZERO)];
        if let Some(speed) = striker {
            let ball = Cuboid::new(DVec3::splat(0.1)).unwrap();
            awake.push(item(solid(1, Arc::new(ball), 41.0), DVec3::Z * speed));
        }
        let contact = ContactImpulse {
            body: awake[0].body.id,
            part: 0,
            other: (
                awake
                    .last()
                    .filter(|_| striker.is_some())
                    .map_or(floor.id, |a| a.body.id),
                0,
            ),
            point: DVec3::ZERO,
            impulse,
            impact,
        };
        let mut sleeping = Sleeping::default();
        let (mut cache, mut gaps) = (Cache::default(), Gaps::default());
        let fixed = [floor];
        (1..=300).find_map(|step| {
            let none = Touches::new();
            let found = sleeping.settle(
                &awake,
                &fixed,
                &[contact],
                (&none, H),
                &mut cache,
                &mut gaps,
            );
            let slept = found.contains(&contact.body);
            assert!(!slept || sleeping.impulses().iter().all(|kept| !kept.impact));
            slept.then(|| f64::from(step) * H)
        })
    }

    #[test]
    fn a_motionless_body_sleeps_despite_endless_false_shocks() {
        assert!((sleeps_at(DVec3::Z, false, None).unwrap() - TIME).abs() <= 2.0 * H);
        assert!((sleeps_at(DVec3::Z, true, None).unwrap() - CALM).abs() <= 2.0 * H);
        // Un corps qui bouge encore donne de vrais chocs.
        assert_eq!(sleeps_at(DVec3::Z, true, Some(1.0)), None);
    }

    #[test]
    fn balance_is_judged_along_the_weight_and_not_a_skewed_contact_sum() {
        // 3 % de travers : 60 cm à mi-hauteur, au-delà du bord à 50 cm.
        let skewed = DVec3::new(0.03, 0.0, 1.0);
        assert!(sleeps_at(skewed, false, None).is_some());
    }
}
