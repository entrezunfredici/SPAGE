//! Impulsions de contact avec rotation et frottement de Coulomb.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use std::collections::BTreeMap;

use glam::{DMat3, DQuat, DVec3};

use crate::{Collider, Compute};

mod kernel;

use kernel::{Impulse, Kernel};

/// Corps vu par la résolution. Un corps fixe a une masse inverse nulle.
#[derive(Clone)]
pub(crate) struct Solid {
    pub(crate) id: usize,
    /// Position au début du pas.
    pub(crate) start: DVec3,
    /// Position à la fin du pas : proposée en entrée, corrigée en sortie.
    pub(crate) end: DVec3,
    /// Vitesse au début du pas.
    pub(crate) previous: DVec3,
    /// Vitesse à la fin du pas.
    pub(crate) velocity: DVec3,
    /// Orientation au début du pas, puis à la fin après résolution.
    pub(crate) orientation: DQuat,
    pub(crate) previous_angular: DVec3,
    pub(crate) angular: DVec3,
    pub(crate) inverse_mass: f64,
    /// Inverse de l'inertie dans le monde ; nulle si le corps ne tourne pas.
    pub(crate) inverse_inertia: DMat3,
    pub(crate) collider: Collider,
    /// Orientation de fin suivie par le balayage, quand un choc a changé la
    /// rotation pendant le pas ; sinon, la rotation est intégrée sur le pas.
    pub(crate) turned: Option<DQuat>,
}

/// Contrainte en un point de contact.
#[derive(Clone)]
pub(crate) struct Constraint {
    pub(crate) a: usize,
    pub(crate) b: usize,
    /// Rang de la pièce touchée dans chacun des deux corps.
    pub(crate) parts: (usize, usize),
    /// Point de contact dans le monde.
    pub(crate) point: DVec3,
    /// Bras de levier depuis chaque centre de masse.
    pub(crate) arm_a: DVec3,
    pub(crate) arm_b: DVec3,
    /// De `b` vers `a`.
    pub(crate) normal: DVec3,
    /// Vitesse normale à atteindre au moins.
    pub(crate) target: f64,
    pub(crate) friction: f64,
    /// Impulsion normale cumulée, jamais négative.
    pub(crate) push: f64,
    /// Impulsion de frottement cumulée, tangente.
    pub(crate) drag: DVec3,
    /// Part de l'impulsion de compression rendue ensuite ; nulle sans rebond.
    pub(crate) restitution: f64,
}

impl Constraint {
    pub(crate) fn new(
        solids: &[Solid],
        (a, b): (usize, usize),
        position: DVec3,
        centers: (DVec3, DVec3),
        normal: DVec3,
    ) -> Self {
        Self {
            a,
            b,
            parts: (0, 0),
            point: position,
            arm_a: position - centers.0,
            arm_b: position - centers.1,
            normal,
            target: 0.0,
            friction: (solids[a].collider.friction() * solids[b].collider.friction()).sqrt(),
            push: 0.0,
            drag: DVec3::ZERO,
            restitution: 0.0,
        }
    }

    /// Donne les pièces en contact, et leur frottement si elles ont le leur.
    pub(crate) fn touch(&mut self, solids: &[Solid], parts: (usize, usize)) {
        self.parts = parts;
        let friction = |solid: usize, part: usize| {
            let collider = &solids[solid].collider;
            let own = collider.shape().parts().get(part);
            own.and_then(|part| part.shape.friction())
                .unwrap_or(collider.friction())
        };
        self.friction = (friction(self.a, parts.0) * friction(self.b, parts.1)).sqrt();
    }

    /// Vitesse du point de `a` par rapport à celui de `b`.
    pub(crate) fn relative(&self, solids: &[Solid]) -> DVec3 {
        let (a, b) = (&solids[self.a], &solids[self.b]);
        a.velocity + a.angular.cross(self.arm_a) - b.velocity - b.angular.cross(self.arm_b)
    }

    /// Variation de vitesse relative selon `direction` pour une impulsion unité.
    pub(crate) fn response(&self, solids: &[Solid], direction: DVec3) -> f64 {
        let (a, b) = (&solids[self.a], &solids[self.b]);
        let turn = |arm: DVec3, inertia: DMat3| {
            let lever = arm.cross(direction);
            lever.dot(inertia * lever)
        };
        a.inverse_mass
            + b.inverse_mass
            + turn(self.arm_a, a.inverse_inertia)
            + turn(self.arm_b, b.inverse_inertia)
    }

    /// Grandeurs qui ne dépendent que de la géométrie et des inerties : elles
    /// ne changent pas pendant une résolution.
    fn prepare(&self, solids: &[Solid]) -> Prepared {
        let (u, v) = self.normal.any_orthonormal_pair();
        // Réponse tangentielle : matrice 2 × 2 symétrique.
        let after = |direction: DVec3| {
            let (a, b) = (&solids[self.a], &solids[self.b]);
            direction * (a.inverse_mass + b.inverse_mass)
                + (a.inverse_inertia * self.arm_a.cross(direction)).cross(self.arm_a)
                + (b.inverse_inertia * self.arm_b.cross(direction)).cross(self.arm_b)
        };
        let (along_u, along_v) = (after(u), after(v));
        let (uu, uv, vv) = (along_u.dot(u), along_u.dot(v), along_v.dot(v));
        Prepared {
            response: self.response(solids, self.normal),
            u,
            v,
            uu,
            uv,
            vv,
            determinant: uu * vv - uv * uv,
            largest: 0.5 * (uu + vv) + (0.25 * (uu - vv).powi(2) + uv * uv).sqrt(),
        }
    }

    pub(crate) fn apply(&self, solids: &mut [Solid], impulse: DVec3) {
        let a = &mut solids[self.a];
        a.velocity += impulse * a.inverse_mass;
        a.angular += a.inverse_inertia * self.arm_a.cross(impulse);
        let b = &mut solids[self.b];
        b.velocity -= impulse * b.inverse_mass;
        b.angular -= b.inverse_inertia * self.arm_b.cross(impulse);
    }
}

/// Valeurs d'une contrainte constantes pendant [`iterate`].
#[derive(Clone, Copy)]
struct Prepared {
    /// Réponse normale.
    response: f64,
    /// Base tangente.
    u: DVec3,
    v: DVec3,
    /// Réponse tangentielle dans cette base, son déterminant et sa plus grande
    /// valeur propre.
    uu: f64,
    uv: f64,
    vv: f64,
    determinant: f64,
    largest: f64,
}

/// Itérations au plus, par défaut : précis, mais coûteux pour de hautes piles.
pub(crate) const ITERATIONS: usize = 4_000;

/// Tolérance d'une résolution, fixée **groupe par groupe** : un groupe de
/// contacts sans corps mobile commun avec les autres est résolu comme s'il était
/// seul dans la scène, à une précision qui ne dépend que de ses propres corps.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Tolerance<'a> {
    /// Écart de vitesse absolu (m/s).
    Fixed(f64),
    /// Fois la plus grande vitesse des corps du groupe, au moins `1 m/s`.
    Speed(f64),
    /// `Scaled(facteur, échelles, repli)` : fois la plus grande échelle des corps
    /// du groupe (indices de la scène) ; `repli` si elle est nulle (groupe sans
    /// force, qui n'aurait sinon aucune tolérance).
    Scaled(f64, &'a [f64], f64),
    /// Fin des chocs : un groupe qui contient un choc élastique (restitution
    /// `> 0`) suit `elastic` avec la limite d'itérations demandée ; les autres
    /// suivent `resting` avec `limit`.
    Settling {
        elastic: f64,
        resting: (f64, &'a [f64], f64),
        limit: usize,
    },
    /// Seuls les groupes qui contiennent un choc élastique sont résolus, à la
    /// tolérance donnée ; les autres ne sont pas touchés. Le nombre est l'effort
    /// demandé pour les appuis (voir [`elastic_limit`]).
    ElasticOnly(&'a Tolerance<'a>, usize),
}

/// Passages au plus d'un groupe de `count` contacts qui contient un choc
/// élastique : `limit`, mais pas plus de travail que pour [`SHARED`] contacts,
/// sans descendre sous l'`effort` demandé pour les appuis. À effort maximal, rien
/// n'est réduit. Sans cette borne, la dalle de 100 m qui se brise passait
/// plusieurs secondes sur un seul pas (3500 contacts, 4000 passages).
fn elastic_limit(limit: usize, effort: usize, count: usize) -> usize {
    limit.min(effort.max(limit * SHARED / count.max(1)))
}

impl Tolerance<'_> {
    /// Tolérance et limite d'itérations d'un groupe de contraintes
    /// `constraints`, de limite demandée `limit` ; `members` donne l'indice dans
    /// la scène et l'état de chacun de ses corps.
    fn bound<'s>(
        &self,
        members: impl Iterator<Item = (usize, &'s Solid)>,
        constraints: &[Constraint],
        limit: usize,
    ) -> (f64, usize) {
        let elastic = constraints.iter().any(|c| c.restitution > 0.0);
        match *self {
            Self::Settling {
                elastic: factor,
                resting: (scale, scales, fallback),
                limit: resting,
            } => {
                if elastic {
                    let limit = elastic_limit(limit, resting, constraints.len());
                    (Self::Speed(factor).of(members), limit)
                } else {
                    (Self::Scaled(scale, scales, fallback).of(members), resting)
                }
            }
            Self::ElasticOnly(inner, effort) => {
                let (bound, limit) = inner.bound(members, constraints, limit);
                let limit = elastic_limit(limit, effort, constraints.len());
                (bound, if elastic { limit } else { 0 })
            }
            _ => (self.of(members), limit),
        }
    }

    /// Tolérance d'un groupe : `members` donne l'indice dans la scène et l'état
    /// de chacun de ses corps.
    fn of<'s>(&self, members: impl Iterator<Item = (usize, &'s Solid)>) -> f64 {
        match *self {
            Self::Settling { .. } | Self::ElasticOnly(..) => {
                unreachable!("tolérance par groupe : voir `bound`")
            }
            Self::Fixed(value) => value,
            Self::Speed(factor) => {
                factor
                    * members
                        .map(|(_, s)| s.velocity.length())
                        .fold(0.0, f64::max)
                        .max(1.0)
            }
            Self::Scaled(factor, scales, fallback) => {
                let largest = members.map(|(i, _)| scales[i]).fold(0.0, f64::max);
                factor * if largest > 0.0 { largest } else { fallback }
            }
        }
    }
}

/// Écart rapporté à la tolérance.
fn ratio(change: f64, tolerance: f64) -> f64 {
    if tolerance > 0.0 {
        change / tolerance
    } else if change == 0.0 {
        0.0
    } else {
        f64::INFINITY
    }
}

/// Gauss-Seidel projeté : impulsions successives et cumulées. La normale ne tire
/// jamais ; le frottement reste dans le cône `|Pt| ≤ μ Pn`. Les passages sont
/// accélérés par un gradient conjugué non lisse ([`Conjugate`]).
///
/// Chaque **groupe** de contacts sans corps mobile commun est mené seul à sa
/// propre tolérance ([`Tolerance`]), jusqu'à ce que plus aucune de ses vitesses ne
/// change de plus qu'elle : le résultat d'un groupe ne dépend pas des autres
/// (avant le 24 décembre 2026, les premières passes et la tolérance portaient sur
/// toute la scène, et une pile changeait selon ce qui se passait ailleurs). Les
/// groupes sont répartis sur les cœurs ; le résultat est le même au bit près quel
/// que soit leur nombre.
///
/// Retourne le plus grand écart restant, rapporté à la tolérance de son groupe
/// (`≤ 1` : convergé).
pub(crate) fn iterate(
    compute: &Compute,
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: Tolerance<'_>,
    limit: usize,
) -> f64 {
    iterate_from(compute, solids, constraints, tolerance, limit, &[])
}

/// Comme [`iterate`], sans reprendre les groupes dont toutes les contraintes
/// sont de rang `< from` : déjà résolus à un tour précédent et inchangés depuis,
/// les reprendre les modifierait sous leur tolérance selon que d'autres groupes
/// ont demandé un tour de plus.
///
/// `known` : impulsions (poussée, frottement) des contraintes déjà résolues à
/// l'entrée, les premières ; `from` est leur nombre. Un groupe qui n'a pas
/// convergé ne gagne pas d'énergie par rapport à elles ([`restrain`]).
pub(crate) fn iterate_from(
    compute: &Compute,
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: Tolerance<'_>,
    limit: usize,
    known: &[(f64, DVec3)],
) -> f64 {
    let from = known.len();
    if constraints.len() <= from {
        return 0.0;
    }
    let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(solids)).collect();
    // Un choc entre deux corps n'a qu'un groupe : inutile de parcourir la scène.
    let pair = |c: &Constraint| (c.a, c.b);
    let single = constraints.iter().all(|c| pair(c) == pair(&constraints[0]));
    if single {
        let (a, b) = pair(&constraints[0]);
        let members = [(a, &solids[a]), (b, &solids[b])].into_iter();
        let (bound, limit) = tolerance.bound(members, constraints, limit);
        let change = settle_group(solids, constraints, &prepared, bound, limit);
        if change > bound {
            restrain(solids, constraints, |k| known.get(k).copied());
        }
        return ratio(change, bound);
    }
    let mut islands = islands(solids, constraints, &prepared);
    islands.retain(|island| island.ranks.last().is_some_and(|&rank| rank >= from));
    let bounds: Vec<(f64, usize)> = islands
        .iter()
        .map(|island| {
            let members = island.bodies.iter().copied().zip(&island.solids);
            tolerance.bound(members, &island.constraints, limit)
        })
        .collect();
    let mut work: Vec<(Island, (f64, usize))> = islands.into_iter().zip(bounds).collect();
    let solve = |(island, (bound, limit)): &mut (Island, (f64, usize))| {
        island.change = settle_group(
            &mut island.solids,
            &mut island.constraints,
            &island.prepared,
            *bound,
            *limit,
        );
        // Un groupe que la tolérance laisse de côté (limite nulle) n'a pas bougé.
        if *limit > 0 && island.change > *bound {
            let ranks = &island.ranks;
            restrain(&mut island.solids, &mut island.constraints, |k| {
                known.get(ranks[k]).copied()
            });
        }
    };
    if constraints.len() >= SHARED {
        compute.for_each_mut_from(2, &mut work, |_, item| solve(item));
    } else {
        work.iter_mut().for_each(solve);
    }
    let worst = work
        .iter()
        .map(|(island, (bound, _))| ratio(island.change, *bound))
        .fold(0.0, f64::max);
    for (island, _) in work {
        island.write_back(solids, constraints);
    }
    worst
}

/// Empêche un groupe **non convergé** de gagner de l'énergie.
///
/// Avec `P` les impulsions ajoutées depuis `known` (zéro au départ) et `v` les
/// vitesses obtenues, une solution exacte vérifie `P · v ≤ Σ P_n c` : une poussée
/// n'agit qu'à sa vitesse visée `c ≤ 0`, le frottement s'oppose au glissement. Des
/// poussées trop fortes donnent plus. On les multiplie alors toutes par le
/// facteur `s < 1` qui rétablit l'égalité ; l'énergie échangée vaut
/// `s Σ P_n c − ½ s² P · A P ≤ 0`. Les impulsions restent dans le cône de Coulomb,
/// qui est convexe, et la quantité de mouvement est conservée.
fn restrain(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    known: impl Fn(usize) -> Option<(f64, DVec3)>,
) {
    let (mut power, mut wanted) = (0.0, 0.0);
    let mut added: Vec<(f64, DVec3)> = Vec::with_capacity(constraints.len());
    for (k, c) in constraints.iter().enumerate() {
        let (push, drag) = known(k).unwrap_or_default();
        let (push, drag) = (c.push - push, c.drag - drag);
        power += (c.normal * push + drag).dot(c.relative(solids));
        wanted += push.max(0.0) * c.target.min(0.0);
        added.push((push, drag));
    }
    if power <= wanted {
        return;
    }
    let totals = totals(constraints, &added);
    // `P · A P` : ce que les impulsions ont changé à leur propre puissance.
    let response: f64 = totals
        .iter()
        .map(|(&body, (linear, angular))| {
            let s = &solids[body];
            linear.length_squared() * s.inverse_mass + angular.dot(s.inverse_inertia * *angular)
        })
        .sum();
    if response <= 0.0 {
        return;
    }
    let excess = ((power - wanted) / response).min(1.0);
    withdraw(solids, constraints, &totals, &added, excess);
}

/// Impulsion et moment reçus par chaque corps pour ces impulsions de contact.
fn totals(constraints: &[Constraint], impulses: &[(f64, DVec3)]) -> Totals {
    let mut totals = Totals::new();
    for (c, &(push, drag)) in constraints.iter().zip(impulses) {
        let impulse = c.normal * push + drag;
        for (body, arm, impulse) in [(c.a, c.arm_a, impulse), (c.b, c.arm_b, -impulse)] {
            let entry = totals.entry(body).or_default();
            entry.0 += impulse;
            entry.1 += arm.cross(impulse);
        }
    }
    totals
}

/// Par corps : quantité de mouvement et moment cinétique reçus.
type Totals = BTreeMap<usize, (DVec3, DVec3)>;

/// Retire la fraction `part` de ces impulsions, aux corps comme aux cumuls.
fn withdraw(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    totals: &Totals,
    impulses: &[(f64, DVec3)],
    part: f64,
) {
    for (&body, &(linear, angular)) in totals {
        let s = &mut solids[body];
        s.velocity -= linear * (s.inverse_mass * part);
        s.angular -= s.inverse_inertia * angular * part;
    }
    for (c, &(push, drag)) in constraints.iter_mut().zip(impulses) {
        c.push = (c.push - push * part).max(0.0);
        c.drag -= drag * part;
    }
}

/// Un groupe : [`BURST`] passes, puis [`converge`] s'il n'a pas fini.
fn settle_group(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    tolerance: f64,
    limit: usize,
) -> f64 {
    let change = passes(solids, constraints, prepared, tolerance, limit.min(BURST));
    if change <= tolerance || limit <= BURST {
        return change;
    }
    converge(
        solids,
        constraints,
        prepared,
        change,
        tolerance,
        limit,
        DENSE,
    )
}

/// Mène un groupe à la tolérance, `limit` passes au plus en comptant les
/// [`BURST`] premières, qui ont laissé l'écart `change`.
///
/// Un mode lent global (une haute pile qui bascule d'un bloc) fait stagner
/// Gauss-Seidel : toutes les [`BURST`] passes, les contacts qui poussent sont
/// donc résolus **exactement** ([`refine`]), puis Gauss-Seidel reprend pour
/// les bornes et le frottement. La résolution exacte accepte `dense` inconnues au
/// plus.
fn converge(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    mut change: f64,
    tolerance: f64,
    limit: usize,
    dense: usize,
) -> f64 {
    let mut spent = BURST;
    let mut refined = 0;
    while change > tolerance && spent < limit {
        // La résolution exacte coûte cher : on s'en sert tant qu'elle avance.
        if refined == REFINES || !refine(solids, constraints, dense) {
            return passes(solids, constraints, prepared, tolerance, limit - spent);
        }
        refined += 1;
        let burst = BURST.min(limit - spent);
        let before = change;
        change = passes(solids, constraints, prepared, tolerance, burst);
        spent += burst;
        if change > 0.5 * before {
            refined = REFINES;
        }
    }
    change
}

/// Résolutions exactes au plus par appel.
const REFINES: usize = 8;

/// Passes de Gauss-Seidel avant, puis entre les résolutions exactes. Pair, pour
/// que le sens de parcours continue d'alterner.
const BURST: usize = 64;
/// Inconnues au-delà desquelles la matrice dense coûte trop cher.
const DENSE: usize = 800;

/// Part du cône de Coulomb au-delà de laquelle un contact est tenu pour glissant.
const EDGE: f64 = 0.999;

/// Résout exactement, sous l'hypothèse d'adhérence, les contacts qui poussent :
/// inconnues = poussée normale, plus les deux impulsions tangentes des contacts
/// qui n'ont pas atteint le cône de Coulomb ; équations = vitesse normale à la
/// cible et glissement nul. Système `A Δ = b` avec `A = J M⁻¹ Jᵀ` (symétrique,
/// régularisée), par Cholesky.
///
/// Méthode d'ensemble actif : on avance jusqu'à la première borne atteinte ; le
/// contact dont la poussée s'annule est **gelé** (poussée et frottement
/// inchangés), celui qui touche le cône est tenu pour **glissant** (frottement
/// inchangé). On résout de nouveau sans lui, jusqu'à ce que le pas entier soit
/// permis. Retourne `false` s'il n'y avait rien à faire ou si rien n'a pu être
/// résolu.
fn refine(solids: &mut [Solid], constraints: &mut [Constraint], dense: usize) -> bool {
    let mut held = Held::none(constraints);
    let order = elimination(solids, constraints);
    let mut factor: Option<Factor> = None;
    let mut progress = false;
    for _ in 0..ROUNDS {
        let unknowns = unknowns(constraints, &order, &held);
        let n = unknowns.len();
        if n == 0 || n > dense {
            return false;
        }
        // Une inconnue nouvelle (un contact redevenu adhérent) oblige à refactoriser ;
        // de nombreux retraits aussi, quand ils coûtent plus qu'une factorisation.
        let known = factor
            .as_ref()
            .is_some_and(|f| unknowns.iter().all(|&u| f.rank(u).is_some()) && f.worth_keeping(n));
        if !known {
            factor = Factor::new(solids, constraints, &unknowns);
        }
        let mut delta = factor
            .as_mut()
            .and_then(|f| f.solve(solids, constraints, &unknowns));
        // Les retraits ont rendu le complément de Schur trop mal conditionné :
        // une factorisation neuve des seules inconnues restantes.
        if delta.is_none() && known {
            factor = Factor::new(solids, constraints, &unknowns);
            delta = factor
                .as_mut()
                .and_then(|f| f.solve(solids, constraints, &unknowns));
        }
        let Some(delta) = delta else {
            return false;
        };
        // Par contrainte : poussée et frottement avant, et variation du pas complet.
        let mut moves: Vec<(usize, f64, DVec3, f64, DVec3)> = Vec::new();
        for (&(i, d), &step) in unknowns.iter().zip(&delta) {
            if moves.last().is_none_or(|r| r.0 != i) {
                moves.push((
                    i,
                    constraints[i].push,
                    constraints[i].drag,
                    0.0,
                    DVec3::ZERO,
                ));
            }
            let entry = moves.last_mut().expect("entrée ajoutée ci-dessus");
            if d == constraints[i].normal {
                entry.3 += step;
            } else {
                entry.4 += d * step;
            }
        }
        // Fraction du pas à laquelle chaque contrainte atteint sa borne.
        let reach = |&(i, push, drag, d_push, d_drag): &(usize, f64, DVec3, f64, DVec3)| {
            let mu = constraints[i].friction;
            let mut first = f64::INFINITY;
            if push + d_push < 0.0 {
                first = push / -d_push;
            }
            // |drag + t d_drag|² = (μ (push + t d_push))², plus petite racine.
            let a = d_drag.length_squared() - mu * mu * d_push * d_push;
            let b = 2.0 * (drag.dot(d_drag) - mu * mu * push * d_push);
            let c = drag.length_squared() - mu * mu * push * push;
            let end = drag + d_drag;
            let outside = end.length() > mu * (push + d_push) * (1.0 + 1e-12);
            if outside {
                let root = if a.abs() < 1e-300 {
                    -c / b
                } else {
                    let disc = (b * b - 4.0 * a * c).max(0.0).sqrt();
                    let (r1, r2) = ((-b - disc) / (2.0 * a), (-b + disc) / (2.0 * a));
                    [r1, r2]
                        .into_iter()
                        .filter(|r| *r >= 0.0)
                        .fold(f64::INFINITY, f64::min)
                };
                first = first.min(root.clamp(0.0, 1.0));
            }
            first
        };
        let reaches: Vec<f64> = moves.iter().map(reach).collect();
        let scale = reaches.iter().copied().fold(1.0, f64::min).max(0.0);
        for (&(i, push, drag, d_push, d_drag), &at) in moves.iter().zip(&reaches) {
            if at <= scale * (1.0 + 1e-9) && at < 1.0 {
                if (push + d_push < 0.0 && push / -d_push <= scale * (1.0 + 1e-9))
                    || held.sliding[i]
                {
                    // Poussée nulle, ou frottement fixé que la poussée ne couvre plus.
                    held.frozen[i] = true;
                } else {
                    held.sliding[i] = true;
                }
            }
            let (new_push, new_drag) = (push + scale * d_push, drag + d_drag * scale);
            let c = &mut constraints[i];
            let impulse = c.normal * (new_push.max(0.0) - c.push) + (new_drag - c.drag);
            (c.push, c.drag) = (new_push.max(0.0), new_drag);
            let c = c.clone();
            c.apply(solids, impulse);
        }
        if scale >= 1.0 {
            return true;
        }
        progress = true;
    }
    progress
}

/// Contacts que la méthode d'ensemble actif a fixés à une borne.
struct Held {
    frozen: Vec<bool>,
    sliding: Vec<bool>,
}

impl Held {
    fn none(constraints: &[Constraint]) -> Self {
        Self {
            frozen: vec![false; constraints.len()],
            sliding: vec![false; constraints.len()],
        }
    }
}

/// Inconnues de [`refine`] : (contrainte, direction).
fn unknowns(constraints: &[Constraint], order: &[usize], held: &Held) -> Vec<(usize, DVec3)> {
    let mut unknowns: Vec<(usize, DVec3)> = Vec::new();
    for &index in order {
        let c = &constraints[index];
        if c.push <= 0.0 || held.frozen[index] {
            continue;
        }
        unknowns.push((index, c.normal));
        if c.friction > 0.0 && !held.sliding[index] && c.drag.length() < EDGE * c.friction * c.push
        {
            let (u, v) = c.normal.any_orthonormal_pair();
            unknowns.push((index, u));
            unknowns.push((index, v));
        }
    }
    unknowns
}

/// Ordre des contraintes pour [`Factor`], qui range voisins près de voisins : les
/// lignes de la factorisation en profil sont plus courtes. Corps numérotés par
/// Cuthill-McKee inversé (Cuthill et McKee 1969 ; George et Liu 1981, cités de
/// mémoire), contraintes rangées selon leurs corps. Ne change que l'arrondi.
fn elimination(solids: &[Solid], constraints: &[Constraint]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..constraints.len())
        .filter(|&k| constraints[k].push > 0.0)
        .collect();
    let mut bodies: Vec<usize> = order
        .iter()
        .flat_map(|&k| [constraints[k].a, constraints[k].b])
        .filter(|&body| solids[body].inverse_mass > 0.0)
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let local = |body: usize| bodies.binary_search(&body).ok();
    let mut near: Vec<Vec<usize>> = vec![Vec::new(); bodies.len()];
    for &k in &order {
        if let (Some(a), Some(b)) = (local(constraints[k].a), local(constraints[k].b)) {
            near[a].push(b);
            near[b].push(a);
        }
    }
    for list in &mut near {
        list.sort_unstable();
        list.dedup();
    }
    let mut by_degree: Vec<usize> = (0..bodies.len()).collect();
    by_degree.sort_by_key(|&body| near[body].len());
    let mut seen = vec![false; bodies.len()];
    let mut visit: Vec<usize> = Vec::with_capacity(bodies.len());
    let mut next = 0;
    for first in by_degree {
        if !seen[first] {
            seen[first] = true;
            visit.push(first);
        }
        while next < visit.len() {
            let mut found: Vec<usize> = near[visit[next]]
                .iter()
                .copied()
                .filter(|&other| !seen[other])
                .collect();
            found.sort_by_key(|&other| near[other].len());
            for other in found {
                seen[other] = true;
                visit.push(other);
            }
            next += 1;
        }
    }
    let mut place = vec![0; bodies.len()];
    for (rank, &body) in visit.iter().rev().enumerate() {
        place[body] = rank;
    }
    order.sort_by_key(|&k| {
        let (a, b) = (local(constraints[k].a), local(constraints[k].b));
        let (a, b) = (a.map(|a| place[a]), b.map(|b| place[b]));
        match (a, b) {
            (Some(a), Some(b)) => (a.min(b), a.max(b)),
            (Some(one), None) | (None, Some(one)) => (one, one),
            (None, None) => (0, 0),
        }
    });
    order
}

/// Essais d'ensemble actif avant d'y renoncer.
const ROUNDS: usize = 60;

/// Produit scalaire, dans l'ordre. (Quatre accumulateurs, mesurés le
/// 15 décembre 2026, ne rendaient pas `refine` plus rapide et changeaient
/// l'arrondi : deux tours sur treize ne convergeaient plus.)
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Système `A Δ = b` de [`refine`] pour un ensemble d'inconnues, factorisé une
/// fois : `A = L Lᵀ` (Cholesky). Les tours suivants de l'ensemble actif ne font
/// que **retirer** des inconnues (contact gelé ou glissant) ; elles sont alors
/// imposées nulles par un complément de Schur, en `O(n²)` par inconnue retirée au
/// lieu d'une nouvelle factorisation en `O(n³)`.
///
/// Avec `E` les colonnes de l'identité des inconnues retirées, `Y = L⁻¹ E` et
/// `w = L⁻¹ b` : `Δ = L⁻ᵀ (w − Y λ)`, où `(Yᵀ Y) λ = Yᵀ w`. `Yᵀ Y = S Sᵀ` est
/// factorisée au fur et à mesure (une ligne par inconnue retirée). Méthode
/// classique des contraintes d'égalité ; Nocedal et Wright, *Numerical
/// Optimization*, § 16.2 (cité de mémoire).
struct Factor {
    unknowns: Vec<(usize, DVec3)>,
    lower: Profile,
    /// Rang de la première inconnue de chaque contrainte, ou `usize::MAX`.
    first: Vec<usize>,
    removed: Vec<bool>,
    /// Colonnes de `Y`, et lignes de `S` (triangle inférieur).
    columns: Vec<Vec<f64>>,
    schur: Vec<Vec<f64>>,
}

/// Triangle inférieur rangé **en profil** : chaque ligne `i` n'a que ses colonnes
/// `start[i]..=i`. Une pièce ne touche que ses voisines, donc la plupart des
/// lignes commencent par des zéros, que Cholesky ne remplit pas ; les sauter ne
/// change pas un bit. Mesuré : dalle de 10 m brisée, 98 % des multiplications
/// évitées. Méthode du profil (« skyline ») : George et Liu, *Computer Solution
/// of Large Sparse Positive Definite Systems*, 1981 (cité de mémoire).
struct Profile {
    start: Vec<usize>,
    /// Début de chaque ligne dans `values`.
    offsets: Vec<usize>,
    values: Vec<f64>,
}

impl Profile {
    fn zeros(start: Vec<usize>) -> Self {
        let mut offsets = Vec::with_capacity(start.len());
        let mut size = 0;
        for (i, &first) in start.iter().enumerate() {
            offsets.push(size);
            size += i + 1 - first;
        }
        Self {
            start,
            offsets,
            values: vec![0.0; size],
        }
    }

    /// Ligne `i`, de la colonne `start[i]` à la diagonale comprise.
    fn row(&self, i: usize) -> &[f64] {
        let from = self.offsets[i];
        &self.values[from..=from + i - self.start[i]]
    }

    /// Multiplications d'une factorisation, à peu près.
    fn work(&self) -> f64 {
        let lengths = self.start.iter().enumerate().map(|(i, &first)| i - first);
        lengths.map(|n| 0.5 * (n * n) as f64).sum()
    }

    /// Cholesky `L Lᵀ`, en place, ligne par ligne ; `false` si la matrice n'est pas
    /// définie positive (après la régularisation de `1e-9` de la diagonale).
    fn factorize(&mut self) -> bool {
        for i in 0..self.start.len() {
            let first = self.start[i];
            let (done, rest) = self.values.split_at_mut(self.offsets[i]);
            let row = &mut rest[..=i - first];
            for k in first..i {
                let from = first.max(self.start[k]);
                let above = &done[self.offsets[k]..=self.offsets[k] + k - self.start[k]];
                let (known, pivot) = above[from - self.start[k]..].split_at(k - from);
                row[k - first] =
                    (row[k - first] - dot(&row[from - first..k - first], known)) / pivot[0];
            }
            let (known, last) = row.split_at_mut(i - first);
            let diagonal = last[0];
            let pivot = diagonal * (1.0 + 1e-9) - dot(known, known);
            if pivot <= diagonal * 1e-12 || pivot.is_nan() {
                return false;
            }
            last[0] = pivot.sqrt();
        }
        true
    }
}

impl Factor {
    /// Factorise `A` pour ces inconnues ; `None` si elle n'est pas définie
    /// positive (après la régularisation de `1e-9` de la diagonale).
    fn new(
        solids: &[Solid],
        constraints: &[Constraint],
        unknowns: &[(usize, DVec3)],
    ) -> Option<Self> {
        let n = unknowns.len();
        // `A` ne couple deux inconnues que par un corps commun : assemblée corps par
        // corps (corps, rang, signe, bras), dans l'ordre des corps puis des rangs.
        // Triées plutôt que rangées dans une liste par corps de la scène : un choc
        // entre deux corps ne parcourt pas les `N` corps.
        let mut touching: Vec<(usize, usize, f64, DVec3)> = Vec::with_capacity(2 * n);
        for (rank, &(index, _)) in unknowns.iter().enumerate() {
            let c = &constraints[index];
            touching.push((c.a, rank, 1.0, c.arm_a));
            touching.push((c.b, rank, -1.0, c.arm_b));
        }
        // Tri stable : les rangs restent croissants pour chaque corps.
        touching.sort_by_key(|entry| entry.0);
        // Première inconnue couplée à chacune, par un corps mobile commun.
        let mut start: Vec<usize> = (0..n).collect();
        for list in touching.chunk_by(|x, y| x.0 == y.0) {
            if solids[list[0].0].inverse_mass > 0.0 {
                for entry in list {
                    start[entry.1] = start[entry.1].min(list[0].1);
                }
            }
        }
        let mut lower = Profile::zeros(start);
        for list in touching.chunk_by(|x, y| x.0 == y.0) {
            let body = &solids[list[0].0];
            if body.inverse_mass == 0.0 {
                continue;
            }
            for &(_, i, si, ri) in list {
                let di = unknowns[i].1;
                let turn = body.inverse_inertia * ri.cross(di);
                let (from, first) = (lower.offsets[i], lower.start[i]);
                for &(_, j, sj, rj) in list.iter().take_while(|entry| entry.1 <= i) {
                    let dj = unknowns[j].1;
                    lower.values[from + j - first] +=
                        si * sj * (body.inverse_mass * di.dot(dj) + turn.dot(rj.cross(dj)));
                }
            }
        }
        if !lower.factorize() {
            return None;
        }
        let mut first = vec![usize::MAX; constraints.len()];
        for (rank, &(index, _)) in unknowns.iter().enumerate().rev() {
            first[index] = rank;
        }
        Some(Self {
            unknowns: unknowns.to_vec(),
            lower,
            first,
            removed: vec![false; n],
            columns: Vec::new(),
            schur: Vec::new(),
        })
    }

    /// Garder cette factorisation pour `remaining` inconnues coûte-t-il moins
    /// que d'en refaire une ? En multiplications, avec `p` la taille du profil et
    /// `f` le coût de cette factorisation : un retrait `p` (`L⁻¹ e`) plus `m n`
    /// (ligne de `S`), une résolution `2 p + 2 m n` ; une factorisation neuve,
    /// en proportion des inconnues gardées, plus sa résolution.
    fn worth_keeping(&self, remaining: usize) -> bool {
        let n = self.unknowns.len() as f64;
        let m = self.columns.len() as f64;
        let share = remaining as f64 / n;
        let k = (self.unknowns.len() - self.columns.len() - remaining) as f64;
        let profile = self.lower.values.len() as f64;
        let kept = k * (profile + (m + k / 2.0) * n) + 2.0 * profile + 2.0 * (m + k) * n;
        let fresh = share * (self.lower.work() + 2.0 * profile);
        kept < fresh
    }

    /// Rang d'une inconnue dans la factorisation, si elle y est encore.
    fn rank(&self, (index, direction): (usize, DVec3)) -> Option<usize> {
        let start = *self.first.get(index)?;
        (start..self.unknowns.len())
            .take_while(|&rank| self.unknowns[rank].0 == index)
            .find(|&rank| self.unknowns[rank].1 == direction && !self.removed[rank])
    }

    /// `b ← L⁻¹ b`.
    fn forward(&self, b: &mut [f64]) {
        let n = b.len();
        for i in 0..n {
            let row = self.lower.row(i);
            let (known, pivot) = row.split_at(row.len() - 1);
            b[i] = (b[i] - dot(known, &b[self.lower.start[i]..i])) / pivot[0];
        }
    }

    /// Impulsions qui amènent les `unknowns` (un sous-ensemble des inconnues
    /// factorisées, dans le même ordre) à la cible ; les autres restent nulles.
    fn solve(
        &mut self,
        solids: &[Solid],
        constraints: &[Constraint],
        unknowns: &[(usize, DVec3)],
    ) -> Option<Vec<f64>> {
        let n = self.unknowns.len();
        let ranks: Vec<usize> = unknowns
            .iter()
            .map(|&u| self.rank(u))
            .collect::<Option<_>>()?;
        let mut kept = vec![false; n];
        for &rank in &ranks {
            kept[rank] = true;
        }
        for gone in 0..n {
            if kept[gone] || self.removed[gone] {
                continue;
            }
            self.removed[gone] = true;
            let mut column = vec![0.0; n];
            column[gone] = 1.0;
            self.forward(&mut column);
            // Nouvelle ligne de `S` : `S s = Yᵀ y`, puis la diagonale.
            let mut row = Vec::with_capacity(self.schur.len() + 1);
            for (m, (other, above)) in self.columns.iter().zip(&self.schur).enumerate() {
                row.push((dot(&column, other) - dot(&row[..m], &above[..m])) / above[m]);
            }
            let pivot = dot(&column, &column) - dot(&row, &row);
            if pivot <= 1e-12 * dot(&column, &column) || pivot.is_nan() {
                return None;
            }
            row.push(pivot.sqrt());
            self.schur.push(row);
            self.columns.push(column);
        }

        let goals: Vec<f64> = unknowns
            .iter()
            .map(|&(index, direction)| {
                let c = &constraints[index];
                let goal = if direction == c.normal { c.target } else { 0.0 };
                goal - c.relative(solids).dot(direction)
            })
            .collect();
        let delta = self.substitute(&ranks, &goals);
        delta.iter().all(|d| d.is_finite()).then_some(delta)
    }

    /// `Δ` des inconnues de rangs `ranks` pour le second membre `goals` (dans le
    /// même ordre), les inconnues retirées imposées nulles.
    fn substitute(&self, ranks: &[usize], goals: &[f64]) -> Vec<f64> {
        let n = self.unknowns.len();
        let mut w = vec![0.0; n];
        for (&rank, &goal) in ranks.iter().zip(goals) {
            w[rank] = goal;
        }
        self.forward(&mut w);
        // `S Sᵀ λ = Yᵀ w`, puis `w ← w − Y λ`.
        let m = self.columns.len();
        let mut lambda: Vec<f64> = self.columns.iter().map(|y| dot(y, &w)).collect();
        for i in 0..m {
            lambda[i] = (lambda[i] - dot(&self.schur[i][..i], &lambda[..i])) / self.schur[i][i];
        }
        for i in (0..m).rev() {
            lambda[i] /= self.schur[i][i];
            let value = lambda[i];
            for k in 0..i {
                lambda[k] -= self.schur[i][k] * value;
            }
        }
        for (y, value) in self.columns.iter().zip(&lambda) {
            for (w, y) in w.iter_mut().zip(y) {
                *w -= value * y;
            }
        }
        // `Lᵀ Δ = w`.
        for i in (0..n).rev() {
            let row = self.lower.row(i);
            let (known, pivot) = row.split_at(row.len() - 1);
            w[i] /= pivot[0];
            let value = w[i];
            for (w, l) in w[self.lower.start[i]..i].iter_mut().zip(known) {
                *w -= l * value;
            }
        }
        ranks.iter().map(|&rank| w[rank]).collect()
    }
}

/// Au plus `limit` passages sur un groupe, jusqu'à ce que rien ne change de plus
/// de `tolerance` ; retourne le dernier plus grand changement. Chaque passage sauf
/// le dernier est suivi du pas de [`Conjugate`]. Toujours dans le même ordre : le
/// gradient conjugué suppose que chaque passage applique la même opération.
fn passes(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    tolerance: f64,
    limit: usize,
) -> f64 {
    let mut kernel = Kernel::new(solids, constraints, prepared);
    let ranks: Vec<usize> = (0..kernel.len()).collect();
    let mut conjugate = Conjugate::default();
    let mut change = 0.0;
    for pass in 0..limit {
        conjugate.record(&kernel, &ranks);
        change = ranks.iter().map(|&k| kernel.solve(k)).fold(0.0, f64::max);
        if change <= tolerance || pass + 1 == limit {
            break;
        }
        conjugate.step(&mut kernel, &ranks);
    }
    kernel.finish(solids, constraints);
    change
}

/// Gradient conjugué non lisse de type Fletcher-Reeves (Silcowitz-Hansen,
/// Niebe, Erleben 2010, section 4) : un passage de Gauss-Seidel projeté donne le
/// résidu `r = λ_après − λ_avant` ; avec `β = ‖r‖² / ‖r_précédent‖²`, on ajoute
/// `β p` aux impulsions, puis `p ← β p + r`. Si `β > 1`, l'écart grandit : la
/// direction repart de zéro. Pas entier, sans recherche linéaire (les auteurs
/// n'y ont rien gagné).
///
/// Écart à l'article : après le pas ajouté, la poussée est ramenée à `≥ 0` et le
/// frottement dans le cône. L'article raisonne sur des bornes en boîte, affines
/// en `λ` ; le cône ne l'est pas, et sans projection un choc contre une pile
/// endormie transmettait `7 %` de quantité de mouvement en moins.
///
/// Impulsions et vitesses restent liées : le pas ajouté est appliqué aux corps.
#[derive(Default)]
struct Conjugate {
    /// Impulsions avant le passage, puis résidu du passage.
    before: Vec<Impulse>,
    direction: Vec<Impulse>,
    /// `‖r‖²` du passage précédent ; `None` si la direction repart de zéro.
    previous: Option<f64>,
}

impl Conjugate {
    /// La direction repart de zéro (l'ensemble des contraintes a changé).
    fn restart(&mut self) {
        self.previous = None;
    }

    /// Retient les impulsions des contraintes `ranks` avant un passage.
    fn record(&mut self, kernel: &Kernel, ranks: &[usize]) {
        self.before.clear();
        self.before
            .extend(ranks.iter().map(|&k| kernel.impulses[k]));
    }

    /// Pas ajouté après un passage sur les mêmes `ranks`.
    fn step(&mut self, kernel: &mut Kernel, ranks: &[usize]) {
        let mut norm = 0.0;
        for (&k, before) in ranks.iter().zip(&mut self.before) {
            let after = kernel.impulses[k];
            for (before, after) in before.iter_mut().zip(after) {
                *before = after - *before;
                norm += *before * *before;
            }
        }
        match self.previous {
            None => self.direction.clone_from(&self.before),
            Some(previous) if previous <= 0.0 || norm > previous => {
                self.direction.iter_mut().for_each(|p| *p = [0.0; 3]);
            }
            Some(previous) => {
                let beta = norm / previous;
                for ((&k, p), r) in ranks.iter().zip(&mut self.direction).zip(&self.before) {
                    let added = kernel.add(k, p.map(|value| beta * value));
                    *p = [added[0] + r[0], added[1] + r[1], added[2] + r[2]];
                }
            }
        }
        self.previous = Some(norm);
    }
}

/// Recherche de la racine d'un corps, avec raccourcissement des chemins.
fn root(parents: &mut [usize], mut body: usize) -> usize {
    while parents[body] != body {
        parents[body] = parents[parents[body]];
        body = parents[body];
    }
    body
}

/// Racine de chaque corps : deux corps mobiles reliés par une contrainte ont la
/// même. Un corps fixe ne relie rien.
fn roots(solids: &[Solid], constraints: &[Constraint]) -> Vec<usize> {
    let movable = |body: usize| solids[body].inverse_mass > 0.0;
    let mut parents: Vec<usize> = (0..solids.len()).collect();
    for c in constraints {
        if movable(c.a) && movable(c.b) {
            let (a, b) = (root(&mut parents, c.a), root(&mut parents, c.b));
            parents[a] = b;
        }
    }
    parents
}

/// Numéro de groupe de chaque contrainte, dans l'ordre d'apparition. Même
/// partition que [`roots`], mais sur les seuls corps des contraintes : appelée
/// à chaque résolution, y compris pour le choc de deux corps, elle ne parcourt
/// pas les `N` corps de la scène. La numérotation ne dépend que de la partition
/// et de l'ordre des contraintes.
fn groups(solids: &[Solid], constraints: &[Constraint]) -> Vec<usize> {
    let mut bodies: Vec<usize> = constraints.iter().flat_map(|c| [c.a, c.b]).collect();
    bodies.sort_unstable();
    bodies.dedup();
    let local = |body: usize| {
        bodies
            .binary_search(&body)
            .expect("corps d'une contrainte, rangé ci-dessus")
    };
    let movable = |body: usize| solids[body].inverse_mass > 0.0;
    let mut parents: Vec<usize> = (0..bodies.len()).collect();
    for c in constraints {
        if movable(c.a) && movable(c.b) {
            let (a, b) = (
                root(&mut parents, local(c.a)),
                root(&mut parents, local(c.b)),
            );
            parents[a] = b;
        }
    }
    let mut number = vec![usize::MAX; bodies.len()];
    let mut next = 0;
    constraints
        .iter()
        .map(|c| {
            let moving = if movable(c.a) { c.a } else { c.b };
            let head = root(&mut parents, local(moving));
            if number[head] == usize::MAX {
                number[head] = next;
                next += 1;
            }
            number[head]
        })
        .collect()
}

/// Contacts reliés par des corps mobiles, avec leur copie de ces corps.
struct Island {
    solids: Vec<Solid>,
    constraints: Vec<Constraint>,
    prepared: Vec<Prepared>,
    /// Rangs d'origine des corps et des contraintes.
    bodies: Vec<usize>,
    ranks: Vec<usize>,
    /// Écart restant après résolution.
    change: f64,
}

impl Island {
    fn write_back(self, solids: &mut [Solid], constraints: &mut [Constraint]) {
        for (solid, &rank) in self.solids.into_iter().zip(&self.bodies) {
            if solid.inverse_mass > 0.0 {
                solids[rank] = solid;
            }
        }
        for (mut c, &rank) in self.constraints.into_iter().zip(&self.ranks) {
            (c.a, c.b) = (constraints[rank].a, constraints[rank].b);
            constraints[rank] = c;
        }
    }
}

/// Découpe en groupes. Un corps fixe ne relie rien : aucune
/// impulsion ne le fait bouger.
fn islands(solids: &[Solid], constraints: &[Constraint], prepared: &[Prepared]) -> Vec<Island> {
    let movable = |body: usize| solids[body].inverse_mass > 0.0;
    let mut parents = roots(solids, constraints);

    let mut islands: Vec<Island> = Vec::new();
    // Îlot de chaque racine, et rang local de chaque corps dans chaque îlot.
    let mut of_root = vec![usize::MAX; solids.len()];
    let mut local: Vec<(usize, usize)> = vec![(usize::MAX, 0); solids.len()];
    for (rank, (c, &values)) in constraints.iter().zip(prepared).enumerate() {
        let moving = if movable(c.a) { c.a } else { c.b };
        let head = root(&mut parents, moving);
        if of_root[head] == usize::MAX {
            of_root[head] = islands.len();
            islands.push(Island {
                solids: Vec::new(),
                constraints: Vec::new(),
                prepared: Vec::new(),
                bodies: Vec::new(),
                ranks: Vec::new(),
                change: f64::INFINITY,
            });
        }
        let number = of_root[head];
        let island = &mut islands[number];
        let mut copy = c.clone();
        for body in [&mut copy.a, &mut copy.b] {
            if local[*body].0 != number {
                local[*body] = (number, island.solids.len());
                island.solids.push(solids[*body].clone());
                island.bodies.push(*body);
            }
            *body = local[*body].1;
        }
        island.constraints.push(copy);
        island.prepared.push(values);
        island.ranks.push(rank);
    }
    islands
}

/// Passages entre deux examens de l'ensemble des contacts.
const REVIEW: usize = 5;
/// Contraintes en dessous desquelles un fil à part ne vaut pas sa création.
const SHARED: usize = 64;

/// Gauss-Seidel projeté pour les gros groupes serrés, où la plupart des
/// contacts ne poussent pas.
///
/// - Seuls les contacts **utiles** sont parcourus : ceux qui poussent ou sont
///   violés. Tous sont réexaminés tous les [`REVIEW`] passages.
/// - Ils sont parcourus **de proche en proche** à partir du décor fixe, avec le
///   pas de [`Conjugate`] après chaque passage ; sa direction repart de zéro
///   quand l'examen change l'ensemble parcouru.
/// - Arrêt quand, sur **tous** les contacts du groupe, ni l'approche en trop ni,
///   là où l'on pousse, la séparation en trop ne dépassent la tolérance du
///   groupe ([`Tolerance`], m/s), ou après `limit` passages.
///
/// Retourne la pire approche en trop restante, rapportée à la tolérance de son
/// groupe. Les groupes sans corps mobile commun sont résolus séparément, chacun
/// comme s'il était seul, sur plusieurs cœurs : le résultat ne dépend pas de leur
/// nombre. Les groupes dont toutes les contraintes sont de rang `< from` ne sont
/// pas repris (voir [`iterate_from`]).
pub(crate) fn iterate_useful(
    compute: &Compute,
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: Tolerance<'_>,
    limit: usize,
    from: usize,
) -> f64 {
    let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(solids)).collect();
    let mut islands = islands(solids, constraints, &prepared);
    islands.retain(|island| island.ranks.last().is_some_and(|&rank| rank >= from));
    let large = islands
        .iter()
        .filter(|i| i.constraints.len() >= SHARED)
        .count();
    let bounds: Vec<(f64, usize)> = islands
        .iter()
        .map(|island| {
            let members = island.bodies.iter().copied().zip(&island.solids);
            tolerance.bound(members, &island.constraints, limit)
        })
        .collect();
    let mut work: Vec<(Island, (f64, usize))> = islands.into_iter().zip(bounds).collect();
    let solve = |(island, (bound, limit)): &mut (Island, (f64, usize))| {
        island.change = useful(
            &mut island.solids,
            &mut island.constraints,
            &island.prepared,
            *bound,
            *limit,
        );
    };
    if large > 1 {
        compute.for_each_mut_from(2, &mut work, |_, item| solve(item));
    } else {
        work.iter_mut().for_each(solve);
    }
    let worst = work
        .iter()
        .map(|(island, (bound, _))| ratio(island.change, *bound))
        .fold(0.0, f64::max);
    for (island, _) in work {
        island.write_back(solids, constraints);
    }
    worst
}

/// Rangs des contraintes, des plus proches du décor fixe aux plus éloignées.
fn from_ground(solids: &[Solid], constraints: &[Constraint]) -> Vec<usize> {
    let mut level: Vec<usize> = solids
        .iter()
        .map(|s| if s.inverse_mass > 0.0 { usize::MAX } else { 0 })
        .collect();
    let mut depth = 0;
    let mut grew = true;
    while grew {
        grew = false;
        for c in constraints {
            for (from, to) in [(c.a, c.b), (c.b, c.a)] {
                if level[from] == depth && level[to] == usize::MAX {
                    level[to] = depth + 1;
                    grew = true;
                }
            }
        }
        depth += 1;
    }
    let mut order: Vec<usize> = (0..constraints.len()).collect();
    order.sort_by_key(|&i| level[constraints[i].a].min(level[constraints[i].b]));
    order
}

/// [`iterate_useful`] sur un seul groupe.
fn useful(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    accuracy: f64,
    limit: usize,
) -> f64 {
    let order = from_ground(solids, constraints);
    let mut active: Vec<usize> = Vec::with_capacity(order.len());
    let mut kept: Vec<usize> = Vec::with_capacity(order.len());
    let mut kernel = Kernel::new(solids, constraints, prepared);
    let mut conjugate = Conjugate::default();
    for pass in 0..=limit {
        if pass > 0 {
            conjugate.step(&mut kernel, &active);
        }
        if pass % REVIEW == 0 || pass == limit {
            kept.clone_from(&active);
            active.clear();
            let (mut lack, mut excess) = (0.0_f64, 0.0_f64);
            for &k in &order {
                let missing = kernel.missing(k);
                let pushes = kernel.impulses[k][0] > 0.0;
                lack = lack.max(missing);
                if pushes {
                    excess = excess.max(-missing);
                }
                if pushes || missing > 0.0 {
                    active.push(k);
                }
            }
            if lack <= accuracy && excess <= accuracy {
                break;
            }
            if kept != active {
                conjugate.restart();
            }
        }
        if pass == limit {
            break;
        }
        conjugate.record(&kernel, &active);
        for &k in &active {
            kernel.solve(k);
        }
    }
    kernel.finish(solids, constraints);
    constraints
        .iter()
        .map(|c| c.target - c.relative(solids).dot(c.normal))
        .fold(0.0, f64::max)
}

/// Rebond selon **Poisson** : après la compression résolue par [`iterate`], on
/// rend à chaque point une fraction de l'impulsion qu'il a reçue, puis on
/// empêche de nouveaux rapprochements. Pour un seul point c'est la loi
/// `v⁺ = -e v⁻` ; à plusieurs points, contrairement à viser `-e v⁻` en chacun,
/// cela ne crée pas d'énergie. `limit` et `effort` : voir [`elastic_limit`].
///
/// `known` : impulsions (poussée, frottement) que les contraintes avaient déjà
/// avant cette compression, et dont le rebond a donc déjà été rendu ; vide pour un
/// premier tour. Les contraintes d'un tour précédent doivent être passées avec les
/// nouvelles : sans elles, une pièce coincée entre un corps lourd qui rebondit et
/// le sol est envoyée **dans** le sol (`+5,3 kJ` en un pas sur une pièce de
/// 0,47 kg, mesuré).
///
/// Le rebond d'un groupe ne lui laisse jamais plus d'énergie qu'avant la
/// compression ([`cap_rebound`]).
pub(crate) fn rebound(
    compute: &Compute,
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: Tolerance<'_>,
    (limit, effort): (usize, usize),
    known: &[(f64, DVec3)],
) {
    // Impulsions de ce tour ; poussée négative si un contact a été déchargé.
    let fresh: Vec<(f64, DVec3)> = constraints
        .iter()
        .enumerate()
        .map(|(i, c)| match known.get(i) {
            Some(&(push, drag)) => (c.push - push, c.drag - drag),
            None => (c.push, c.drag),
        })
        .collect();
    if !constraints
        .iter()
        .zip(&fresh)
        .any(|(c, &(push, _))| c.restitution > 0.0 && push > 0.0)
    {
        return;
    }
    for (c, &(push, _)) in constraints.iter().zip(&fresh) {
        c.apply(solids, c.normal * (c.restitution * push.max(0.0)));
    }
    // Nouvelle passe : les cumuls repartent de zéro, rien n'est repris.
    let kept: Vec<(f64, DVec3)> = constraints.iter().map(|c| (c.push, c.drag)).collect();
    for c in constraints.iter_mut() {
        c.push = 0.0;
        c.drag = DVec3::ZERO;
    }
    // Seuls les groupes qui rebondissent : les autres gardent leurs impulsions,
    // rendues ci-dessous, sans être repris.
    iterate_from(
        compute,
        solids,
        constraints,
        Tolerance::ElasticOnly(&tolerance, effort),
        limit,
        &vec![(0.0, DVec3::ZERO); known.len()],
    );
    cap_rebound(solids, constraints, &fresh);
    for ((c, (push, drag)), (fresh, _)) in constraints.iter_mut().zip(kept).zip(fresh) {
        let fresh = fresh.max(0.0);
        c.push += fresh * (1.0 + c.restitution) + (push - fresh);
        c.drag += drag;
    }
}

/// Un rebond rend au plus l'énergie que la compression a absorbée.
///
/// La loi de Poisson ne le garantit pas seule : des coefficients différents dans
/// un même groupe, le frottement ou une résolution arrêtée trop tôt peuvent en
/// créer (une pièce de 0,5 kg sous un bloc de 1,4 t reçoit d'abord un rebond de
/// plusieurs kJ, que la résolution doit lui reprendre). Pour chaque groupe, on ne
/// garde alors que la plus grande part `s < 1` du rebond qui ramène l'énergie
/// d'avant la compression. Les vitesses sont entre celles de l'arrêt et celles du
/// rebond complet : les bornes, convexes, restent respectées.
///
/// À l'entrée, les cumuls de `constraints` sont ceux de la seconde résolution et
/// `fresh` les impulsions de la compression.
fn cap_rebound(solids: &mut [Solid], constraints: &mut [Constraint], fresh: &[(f64, DVec3)]) {
    let returned: Vec<(f64, DVec3)> = constraints
        .iter()
        .zip(fresh)
        .map(|(c, &(push, _))| (c.push + c.restitution * push.max(0.0), c.drag))
        .collect();
    let (compressed, returned) = (totals(constraints, fresh), totals(constraints, &returned));
    // Par groupe : `E(s) - E_avant = a s² + b s + c`, `s` la part rendue.
    let group = groups(solids, constraints);
    let mut of_body: BTreeMap<usize, usize> = BTreeMap::new();
    for (c, &g) in constraints.iter().zip(&group) {
        for body in [c.a, c.b] {
            if solids[body].inverse_mass > 0.0 {
                of_body.insert(body, g);
            }
        }
    }
    let count = group.iter().map(|&g| g + 1).max().unwrap_or(0);
    let mut terms = vec![(0.0, 0.0, 0.0, 0.0); count];
    for (&body, &g) in &of_body {
        let s = &solids[body];
        let change = |(linear, angular): (DVec3, DVec3)| {
            (linear * s.inverse_mass, s.inverse_inertia * angular)
        };
        // Travail d'une impulsion à vitesse donnée : `P · v + L · ω`.
        let work = |(p, l): (DVec3, DVec3), (v, w): (DVec3, DVec3)| p.dot(v) + l.dot(w);
        let (squeeze, back) = (compressed[&body], returned[&body]);
        let bounce = change(back);
        let stopped = (s.velocity - bounce.0, s.angular - bounce.1);
        let term = &mut terms[g];
        term.0 += 0.5 * work(back, bounce);
        term.1 += work(back, stopped);
        // `E_arrêt - E_avant = P · v_arrêt - ½ P · A P`.
        term.2 += work(squeeze, stopped) - 0.5 * work(squeeze, change(squeeze));
        term.3 += 0.5 * work(squeeze, change(squeeze)) + 0.5 * work(back, bounce);
    }
    // Fraction du rebond à retirer, par groupe.
    let parts: Vec<f64> = terms
        .iter()
        .map(|&(a, b, c, scale)| {
            // Marge d'arrondi : un choc parfaitement élastique rend tout.
            let slack = 1e-9 * scale;
            if a <= 0.0 || a + b + c <= slack {
                return 0.0;
            }
            if c >= 0.0 {
                return 1.0;
            }
            // `c < 0 < a` : une seule racine positive.
            let root = (b * b - 4.0 * a * c).sqrt();
            let kept = if b > 0.0 {
                -2.0 * c / (b + root)
            } else {
                (root - b) / (2.0 * a)
            };
            1.0 - kept.clamp(0.0, 1.0)
        })
        .collect();
    if parts.iter().all(|&part| part == 0.0) {
        return;
    }
    for (&body, &g) in &of_body {
        let (linear, angular) = returned[&body];
        let s = &mut solids[body];
        s.velocity -= linear * (s.inverse_mass * parts[g]);
        s.angular -= s.inverse_inertia * angular * parts[g];
    }
    for ((c, &g), &(push, _)) in constraints.iter_mut().zip(&group).zip(fresh) {
        // Le cumul rend ensuite `e` fois la compression : on en retire la part.
        let extra = c.restitution * push.max(0.0);
        c.push = (c.push + extra) * (1.0 - parts[g]) - extra;
        c.drag *= 1.0 - parts[g];
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::Sphere;

    /// Le rangement en profil redonne la matrice : `L Lᵀ = A`, et refuse une
    /// matrice qui n'est pas définie positive.
    #[test]
    fn a_profile_factor_gives_the_matrix_back() {
        let start = vec![0, 0, 2, 1, 2, 0];
        let entry = |i: usize, j: usize| match i == j {
            true => 10.0 + i as f64,
            false => 1.0 / (1 + i + 2 * j) as f64,
        };
        let filled = |diagonal: f64| {
            let mut profile = Profile::zeros(start.clone());
            for (i, &first) in start.iter().enumerate() {
                for j in first..=i {
                    let value = if i == j {
                        diagonal * entry(i, j)
                    } else {
                        entry(i, j)
                    };
                    profile.values[profile.offsets[i] + j - first] = value;
                }
            }
            profile
        };
        let mut factor = filled(1.0);
        assert!(factor.factorize());
        let l = |i: usize, j: usize| match j >= start[i] && j <= i {
            true => factor.row(i)[j - start[i]],
            false => 0.0,
        };
        for (i, &first) in start.iter().enumerate() {
            for j in 0..=i {
                let product: f64 = (0..=j).map(|k| l(i, k) * l(j, k)).sum();
                let expected = if j >= first { entry(i, j) } else { 0.0 };
                assert!((product - expected).abs() <= 1e-7, "{i} {j} : {product}");
            }
        }
        assert!(!filled(-1.0).factorize());
    }

    /// Piles indépendantes de corps tombant sur un même sol fixe, de masses très
    /// différentes et avec frottement : assez longues à résoudre pour être
    /// réparties.
    /// Le pas de [`Conjugate`] fait mieux que Gauss-Seidel seul à nombre de
    /// passages égal, sans quitter les bornes (poussée `≥ 0`, cône).
    #[test]
    fn the_conjugate_step_converges_faster_than_gauss_seidel() {
        let missing = |solids: &[Solid], constraints: &[Constraint]| {
            constraints
                .iter()
                .map(|c| c.target - c.relative(solids).dot(c.normal))
                .fold(0.0, f64::max)
        };
        for friction in [0.0, 0.5] {
            let (mut plain, mut alone) = piles(&[12], friction);
            let prepared: Vec<Prepared> = alone.iter().map(|c| c.prepare(&plain)).collect();
            for _ in 0..300 {
                pass_once(&mut plain, &mut alone, &prepared);
            }
            let (mut solids, mut constraints) = piles(&[12], friction);
            passes(&mut solids, &mut constraints, &prepared, 0.0, 300);
            let (slow, fast) = (missing(&plain, &alone), missing(&solids, &constraints));
            // Mesuré : `0,42 → 8,0e-4 m/s` sans frottement, `0,42 → 2,6e-3` avec.
            assert!(fast <= 0.01 * slow, "{friction} : {fast} pour {slow}");
            assert!(
                constraints
                    .iter()
                    .all(|c| c.push >= 0.0 && c.drag.length() <= c.friction * c.push + 1e-12)
            );
        }
    }

    /// Passage de référence, écrit directement sur les vecteurs : [`Kernel`] doit
    /// donner le même résultat à l'arrondi près.
    fn pass_once(
        solids: &mut [Solid],
        constraints: &mut [Constraint],
        prepared: &[Prepared],
    ) -> f64 {
        let mut change = 0.0_f64;
        for (c, values) in constraints.iter_mut().zip(prepared) {
            let relative = c.relative(solids);
            let response = values.response;
            let total = (c.push + (c.target - relative.dot(c.normal)) / response).max(0.0);
            let applied = total - c.push;
            c.push = total;
            change = change.max((applied * response).abs());
            c.apply(solids, c.normal * applied);

            // Sans poussée ni frottement acquis, il n'y a rien à calculer.
            if c.friction > 0.0 && (c.push > 0.0 || c.drag != DVec3::ZERO) {
                change = change.max(rub(c, solids, values));
            }
        }
        change
    }

    /// Frottement de Coulomb : adhérence si l'impulsion qui annule le
    /// glissement tient dans le cône, sinon glissement à `μ Pn`. Retourne le
    /// changement de vitesse.
    fn rub(c: &mut Constraint, solids: &mut [Solid], prepared: &Prepared) -> f64 {
        let &Prepared {
            u,
            v,
            uu,
            uv,
            vv,
            determinant,
            largest,
            ..
        } = prepared;
        if determinant <= 0.0 {
            return 0.0;
        }
        let slip = c.relative(solids);
        let (su, sv) = (slip.dot(u), slip.dot(v));
        let stop =
            u * ((uv * sv - vv * su) / determinant) + v * ((uv * su - uu * sv) / determinant);
        let limit = c.friction * c.push;
        let mut total = c.drag + stop;
        if total.length() > limit {
            // Glissement : Coulomb impose une force **opposée au glissement**.
            // La réponse 2 × 2 dévierait sa direction ; on avance donc le long
            // du glissement, d'un pas borné par la plus grande réponse.
            let tangent = slip - c.normal * slip.dot(c.normal);
            total = (c.drag - tangent / largest).clamp_length_max(limit);
        }
        let applied = total - c.drag;
        c.drag = total;
        c.apply(solids, applied);
        applied.length() * uu.max(vv)
    }

    /// Le noyau compact suit la passe de référence, à l'arrondi près.
    #[test]
    fn the_kernel_follows_the_reference_pass() {
        for friction in [0.0, 0.05, 0.5] {
            let (mut plain, mut alone) = piles(&[5, 3], friction);
            let (mut solids, mut constraints) = piles(&[5, 3], friction);
            let prepared: Vec<Prepared> = alone.iter().map(|c| c.prepare(&plain)).collect();
            for _ in 0..40 {
                let expected = pass_once(&mut plain, &mut alone, &prepared);
                let change = passes(&mut solids, &mut constraints, &prepared, 0.0, 1);
                assert!((change - expected).abs() <= 1e-12, "{change} {expected}");
            }
            for (s, e) in solids.iter().zip(&plain) {
                assert!((s.velocity - e.velocity).length() <= 1e-12);
                assert!((s.angular - e.angular).length() <= 1e-12);
            }
            for (c, e) in constraints.iter().zip(&alone) {
                assert!((c.push - e.push).abs() <= 1e-11 && (c.drag - e.drag).length() <= 1e-11);
            }
        }
    }

    fn piles(heights: &[usize], friction: f64) -> (Vec<Solid>, Vec<Constraint>) {
        let collider = Collider::new(Arc::new(Sphere::new(0.5).unwrap()), 0.0)
            .unwrap()
            .with_friction(friction)
            .unwrap();
        let solid = |id: usize, inverse_mass: f64, velocity: DVec3| Solid {
            id,
            start: DVec3::ZERO,
            end: DVec3::ZERO,
            previous: DVec3::ZERO,
            velocity,
            orientation: DQuat::IDENTITY,
            previous_angular: DVec3::ZERO,
            angular: DVec3::ZERO,
            inverse_mass,
            inverse_inertia: DMat3::from_diagonal(DVec3::splat(10.0 * inverse_mass)),
            collider: collider.clone(),
            turned: None,
        };
        let mut solids = vec![solid(0, 0.0, DVec3::ZERO)];
        let mut constraints = Vec::new();
        for (pile, &height) in heights.iter().enumerate() {
            let x = 3.0 * pile as f64;
            let mut below = 0;
            for level in 0..height {
                let body = solids.len();
                // Masses de plus en plus grandes vers le haut.
                let inverse_mass = 1.0 / (1.0 + (level * level * (pile + 1)) as f64);
                solids.push(solid(body, inverse_mass, DVec3::new(0.3, 0.0, -1.0)));
                let height = level as f64;
                for side in [-0.2, 0.2] {
                    let point = DVec3::new(x + side, 0.0, height);
                    let centers = (
                        DVec3::new(x, 0.0, height + 0.5),
                        DVec3::new(x, 0.0, height - 0.5),
                    );
                    constraints.push(Constraint::new(
                        &solids,
                        (body, below),
                        point,
                        centers,
                        DVec3::Z,
                    ));
                }
                below = body;
            }
        }
        (solids, constraints)
    }

    /// Une pièce légère déjà posée au sol, puis un corps lourd qui rebondit sur
    /// elle : le rebond ne la fait pas entrer dans le sol, et ne crée pas
    /// d'énergie, bien que le contact au sol date du tour précédent.
    #[test]
    fn a_later_rebound_keeps_the_contacts_already_found() {
        let (mut solids, mut constraints) = piles(&[2], 0.0);
        solids[2].inverse_mass = 1e-3;
        solids[2].inverse_inertia = DMat3::from_diagonal(DVec3::splat(1e-2));
        for c in &mut constraints[2..] {
            c.restitution = 0.2;
        }
        let compute = Compute::serial();
        let tolerance = Tolerance::Fixed(1e-12);
        let before = energy(&solids);
        // Premier tour : la pièce et le sol seulement.
        iterate(
            &compute,
            &mut solids,
            &mut constraints[..2],
            tolerance,
            4_000,
        );
        let known: Vec<(f64, DVec3)> = constraints[..2].iter().map(|c| (c.push, c.drag)).collect();
        // Second tour : le corps lourd la touche.
        iterate_from(
            &compute,
            &mut solids,
            &mut constraints,
            tolerance,
            4_000,
            &known,
        );
        rebound(
            &compute,
            &mut solids,
            &mut constraints,
            tolerance,
            (4_000, 4_000),
            &known,
        );
        let after = energy(&solids);
        assert!(after <= before, "{before} J puis {after} J");
        for c in &constraints {
            let speed = c.relative(&solids).dot(c.normal);
            assert!(speed >= -1e-9, "approche de {speed} m/s");
        }
        // Le corps lourd repart bien : le rebond a eu lieu.
        assert!(solids[2].velocity.z > 0.1, "{}", solids[2].velocity);
    }

    /// Énergie cinétique des corps mobiles (le premier est le sol).
    fn energy(solids: &[Solid]) -> f64 {
        solids[1..]
            .iter()
            .map(|s| {
                0.5 * s.velocity.length_squared() / s.inverse_mass
                    + 0.5 * s.angular.dot(s.inverse_inertia.inverse() * s.angular)
            })
            .sum()
    }

    /// Une résolution arrêtée bien trop tôt, partie de poussées beaucoup trop
    /// fortes, ne crée pas d'énergie et garde le cône de Coulomb.
    #[test]
    fn an_unconverged_group_gains_no_energy() {
        for (friction, excess) in [(0.0, 100.0), (0.5, 100.0), (0.5, 1_000.0)] {
            let (mut solids, mut constraints) = piles(&[6], friction);
            let before = energy(&solids);
            // Départ à chaud démesuré.
            for c in &mut constraints {
                c.push = excess;
                c.drag = DVec3::X * (friction * excess);
                c.clone().apply(&mut solids, c.normal * c.push + c.drag);
            }
            assert!(energy(&solids) > before);
            let bound = Tolerance::Fixed(1e-12);
            let compute = Compute::serial();
            let left = iterate(&compute, &mut solids, &mut constraints, bound, 1);
            assert!(left > 1.0, "le groupe a convergé : essai sans objet");
            let after = energy(&solids);
            assert!(after <= before * (1.0 + 1e-12), "{before} J puis {after} J");
            assert!(
                constraints
                    .iter()
                    .all(|c| c.push >= 0.0 && c.drag.length() <= c.friction * c.push + 1e-12)
            );
        }
    }

    /// Un rebond arrêté trop tôt, avec une seule face élastique, rend au plus
    /// l'énergie absorbée ; un choc élastique simple la rend toute.
    #[test]
    fn a_rebound_returns_at_most_the_absorbed_energy() {
        let compute = Compute::serial();
        let bound = Tolerance::Fixed(1e-13);
        for limit in [1, 2, 5, 4_000] {
            let (mut solids, mut constraints) = piles(&[4], 0.5);
            solids[4].inverse_mass = 1e-3;
            for c in &mut constraints[6..] {
                c.restitution = 0.9;
            }
            let before = energy(&solids);
            iterate(&compute, &mut solids, &mut constraints, bound, 4_000);
            rebound(
                &compute,
                &mut solids,
                &mut constraints,
                bound,
                (limit, limit),
                &[],
            );
            let after = energy(&solids);
            assert!(
                after <= before * (1.0 + 1e-8),
                "{limit} : {before} J puis {after} J"
            );
            assert!(constraints.iter().all(|c| c.push >= -1e-9));
        }
        let (mut solids, mut constraints) = piles(&[1], 0.0);
        constraints.iter_mut().for_each(|c| c.restitution = 1.0);
        let before = energy(&solids);
        iterate(&compute, &mut solids, &mut constraints, bound, 4_000);
        rebound(
            &compute,
            &mut solids,
            &mut constraints,
            bound,
            (4_000, 4_000),
            &[],
        );
        assert!((energy(&solids) - before).abs() <= 1e-9 * before);
    }

    fn bits(solids: &[Solid], constraints: &[Constraint]) -> Vec<u64> {
        let vectors = solids
            .iter()
            .flat_map(|s| [s.velocity, s.angular])
            .chain(constraints.iter().flat_map(|c| [c.drag, c.normal * c.push]));
        vectors
            .flat_map(|v| v.to_array())
            // `-0.0` et `0.0` sont la même vitesse.
            .map(|value| (value + 0.0).to_bits())
            .collect()
    }

    #[test]
    fn useful_contacts_reach_the_asked_accuracy() {
        // Piles indépendantes, dont les contacts du haut ne servent d'abord pas.
        // Avec frottement, ces piles ne convergent pas en 4000 passages, quelle
        // que soit la méthode : on n'exige alors pas moins bien que la référence.
        let missing = |solids: &[Solid], constraints: &[Constraint]| {
            constraints
                .iter()
                .map(|c| c.target - c.relative(solids).dot(c.normal))
                .fold(0.0, f64::max)
        };
        for friction in [0.0, 0.5] {
            let (mut all, mut every) = piles(&[4, 6, 3, 5, 2], friction);
            let prepared: Vec<Prepared> = every.iter().map(|c| c.prepare(&all)).collect();
            passes(&mut all, &mut every, &prepared, 0.0, 4_000);
            let allowed = f64::max(1e-3, missing(&all, &every));
            let (mut solids, mut constraints) = piles(&[4, 6, 3, 5, 2], friction);
            let fixed = Tolerance::Fixed(1e-3);
            let worst = iterate_useful(
                &Compute::new(),
                &mut solids,
                &mut constraints,
                fixed,
                4_000,
                0,
            );
            let lack = missing(&solids, &constraints);
            assert_eq!(worst.to_bits(), (lack / 1e-3).to_bits());
            assert!(lack <= allowed, "{friction} : {lack} pour {allowed}");
            assert!(
                constraints
                    .iter()
                    .all(|c| c.push >= 0.0 && c.drag.length() <= c.friction * c.push + 1e-12)
            );
            // Même résultat, groupe par groupe ou d'un seul tenant.
            let (mut again, mut repeated) = piles(&[4, 6, 3, 5, 2], friction);
            iterate_useful(&Compute::new(), &mut again, &mut repeated, fixed, 4_000, 0);
            assert_eq!(bits(&again, &repeated), bits(&solids, &constraints));
        }
    }

    #[test]
    fn several_cores_give_the_same_bits_as_one() {
        let (mut capped, mut converged) = (0, 0);
        // Hautes piles frottantes (arrêt à la limite) puis petites piles sans
        // frottement (arrêts sur la tolérance, à des passages différents d'une
        // pile à l'autre).
        let hard: &[usize] = &[12, 30, 7, 30, 2];
        let easy: &[usize] = &[4, 6, 3, 5, 2];
        for (heights, friction, tolerance, limit) in [
            (hard, 0.5, 0.0, 300),
            (hard, 0.5, 1e-9, 700),
            (easy, 0.0, 1e-3, 4_000),
            (easy, 0.0, 1e-6, 4_000),
        ] {
            let (mut alone, mut alone_c) = piles(heights, friction);
            let expected = iterate(
                &Compute::serial(),
                &mut alone,
                &mut alone_c,
                Tolerance::Fixed(tolerance),
                limit,
            );
            assert!(alone_c.len() >= SHARED || friction == 0.0);
            for cores in [2, 3, 8] {
                let (mut solids, mut constraints) = piles(heights, friction);
                let found = iterate(
                    &Compute::with_threads(cores).unwrap(),
                    &mut solids,
                    &mut constraints,
                    Tolerance::Fixed(tolerance),
                    limit,
                );
                assert_eq!(found.to_bits(), expected.to_bits(), "{tolerance} {limit}");
                assert_eq!(bits(&solids, &constraints), bits(&alone, &alone_c));
            }
            if expected <= 1.0 {
                converged += 1;
            } else {
                capped += 1;
            }
        }
        assert!(capped > 0 && converged > 0, "{capped} {converged}");
    }

    /// Un groupe ne dépend pas des autres : résolu avec eux ou seul, mêmes bits.
    /// Piles frottantes (arrêt à la limite), piles sans frottement qui convergent
    /// à des passages différents (avant le 24 décembre 2026, les premières passes
    /// continuaient pour toutes tant qu'une seule n'avait pas fini), et tolérance
    /// relative à la vitesse avec une pile bien plus rapide que les autres.
    #[test]
    fn a_group_is_solved_as_if_it_were_alone() {
        let cases: [(&[usize], f64, f64); 3] = [
            (&[12, 30, 7], 0.5, 1e-9),
            (&[4, 6, 3, 5, 2], 0.0, 1e-6),
            (&[3, 9, 2], 0.0, 1e-7),
        ];
        for (heights, friction, tolerance) in cases {
            // `fast` : la dernière pile tombe bien plus vite que les autres.
            let solve = |heights: &[usize], speed: bool, fast: bool| {
                let (mut solids, mut constraints) = piles(heights, friction);
                if fast {
                    let last = *heights.last().unwrap();
                    let count = solids.len();
                    for s in &mut solids[count - last..] {
                        s.velocity *= 50.0;
                    }
                }
                let rule = if speed {
                    Tolerance::Speed(tolerance)
                } else {
                    Tolerance::Fixed(tolerance)
                };
                iterate(&Compute::new(), &mut solids, &mut constraints, rule, 4_000);
                (solids, constraints)
            };
            for speed in [false, true] {
                let (together, all) = solve(heights, speed, speed);
                for count in 1..heights.len() {
                    let (some, own) = solve(&heights[..count], speed, false);
                    let shared = &together[..some.len()];
                    assert_eq!(bits(&some, &[]), bits(shared, &[]), "{count} piles");
                    assert_eq!(bits(&[], &own), bits(&[], &all[..own.len()]), "{count}");
                }
            }
        }
    }

    /// `iterate_from` ne reprend pas un groupe déjà résolu : ajouter une pile
    /// ensuite laisse les autres au bit près.
    #[test]
    fn a_solved_group_is_not_taken_again() {
        let (mut solids, mut constraints) = piles(&[4, 6], 0.0);
        let first = Tolerance::Fixed(1e-6);
        iterate(&Compute::new(), &mut solids, &mut constraints, first, 4_000);
        let (before, kept) = (bits(&solids, &[]), bits(&[], &constraints));
        // Même scène plus une pile : les contraintes de la troisième pile
        // viennent après celles des deux premières.
        let (mut more, mut more_c) = piles(&[4, 6, 5], 0.0);
        let old = constraints.len();
        more[..solids.len()].clone_from_slice(&solids);
        more_c[..old].clone_from_slice(&constraints);
        let known: Vec<(f64, DVec3)> = more_c[..old].iter().map(|c| (c.push, c.drag)).collect();
        iterate_from(
            &Compute::new(),
            &mut more,
            &mut more_c,
            first,
            4_000,
            &known,
        );
        assert_eq!(bits(&more[..solids.len()], &[]), before);
        assert_eq!(bits(&[], &more_c[..old]), kept);
        assert!(more_c[old..].iter().any(|c| c.push > 0.0));
    }

    /// Retirer des inconnues d'une factorisation gardée donne la solution d'une
    /// factorisation refaite sans elles.
    #[test]
    fn a_kept_factorization_solves_like_a_new_one() {
        let (mut solids, mut constraints) = piles(&[5, 4, 6], 0.5);
        let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(&solids)).collect();
        passes(&mut solids, &mut constraints, &prepared, 0.0, 20);
        let order = elimination(&solids, &constraints);
        let all = unknowns(&constraints, &order, &Held::none(&constraints));
        assert!(all.len() > 30);
        let mut kept = Factor::new(&solids, &constraints, &all).unwrap();
        let full = kept.solve(&solids, &constraints, &all).unwrap();
        // Retraits successifs, comme ceux de l'ensemble actif.
        let mut left = all.clone();
        for step in [7, 3, 11] {
            left = left
                .iter()
                .enumerate()
                .filter(|(rank, _)| rank % step != 1)
                .map(|(_, &u)| u)
                .collect();
            let found = kept.solve(&solids, &constraints, &left).unwrap();
            let fresh = Factor::new(&solids, &constraints, &left)
                .unwrap()
                .solve(&solids, &constraints, &left)
                .unwrap();
            // Le système est mal conditionné (régularisé à `1e-9`) : on compare les
            // résidus des équations, pas les impulsions.
            let before = left
                .iter()
                .map(|&(i, d)| {
                    let c = &constraints[i];
                    let goal = if d == c.normal { c.target } else { 0.0 };
                    (goal - c.relative(&solids).dot(d)).abs()
                })
                .fold(0.0, f64::max);
            for delta in [&found, &fresh] {
                let mut moved = solids.clone();
                for (&(i, d), step) in left.iter().zip(delta) {
                    constraints[i].apply(&mut moved, d * *step);
                }
                for &(i, d) in &left {
                    let c = &constraints[i];
                    let goal = if d == c.normal { c.target } else { 0.0 };
                    let error = (goal - c.relative(&moved).dot(d)).abs();
                    assert!(error <= 1e-6 * before, "{error} pour {before}");
                }
            }
        }
        assert!(full.iter().all(|d| d.is_finite()));
        // Une inconnue déjà retirée n'est plus connue : il faut refactoriser.
        assert!(kept.solve(&solids, &constraints, &all).is_none());
    }
}
