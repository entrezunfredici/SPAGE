//! Impulsions de contact avec rotation et frottement de Coulomb.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use std::sync::OnceLock;

use glam::{DMat3, DQuat, DVec3};

use crate::Collider;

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

    /// Frottement de Coulomb : adhérence si l'impulsion qui annule le
    /// glissement tient dans le cône, sinon glissement à `μ Pn`. Retourne le
    /// changement de vitesse.
    fn rub(&mut self, solids: &mut [Solid], prepared: &Prepared) -> f64 {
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
        let slip = self.relative(solids);
        let (su, sv) = (slip.dot(u), slip.dot(v));
        let stop =
            u * ((uv * sv - vv * su) / determinant) + v * ((uv * su - uu * sv) / determinant);
        let limit = self.friction * self.push;
        let mut total = self.drag + stop;
        if total.length() > limit {
            // Glissement : Coulomb impose une force **opposée au glissement**.
            // La réponse 2 × 2 dévierait sa direction ; on avance donc le long
            // du glissement, d'un pas borné par la plus grande réponse.
            let tangent = slip - self.normal * slip.dot(self.normal);
            total = (self.drag - tangent / largest).clamp_length_max(limit);
        }
        let applied = total - self.drag;
        self.drag = total;
        self.apply(solids, applied);
        applied.length() * uu.max(vv)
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

/// Un passage sur toutes les contraintes ; retourne le plus grand changement de
/// vitesse.
fn pass_once(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    pass: usize,
) -> f64 {
    let mut change = 0.0_f64;
    let count = constraints.len();
    for step in 0..count {
        // Un sens sur deux : l'information monte et descend dans une pile.
        let index = if pass.is_multiple_of(2) {
            step
        } else {
            count - 1 - step
        };
        let c = &mut constraints[index];
        let values = &prepared[index];
        let relative = c.relative(solids);
        let response = values.response;
        let total = (c.push + (c.target - relative.dot(c.normal)) / response).max(0.0);
        let applied = total - c.push;
        c.push = total;
        change = change.max((applied * response).abs());
        c.apply(solids, c.normal * applied);

        // Sans poussée ni frottement acquis, il n'y a rien à calculer.
        if c.friction > 0.0 && (c.push > 0.0 || c.drag != DVec3::ZERO) {
            change = change.max(c.rub(solids, values));
        }
    }
    change
}

/// Passages faits sur un seul cœur avant d'envisager d'en employer plusieurs :
/// la plupart des résolutions finissent avant.
const ALONE: usize = 16;
/// Travail restant (contraintes × passages) en dessous duquel répartir coûte
/// plus cher que calculer.
const WORTH: usize = 20_000;

/// Gauss-Seidel projeté : impulsions successives et cumulées. La normale ne tire
/// jamais ; le frottement reste dans le cône `|Pt| ≤ μ Pn`.
///
/// S'arrête quand plus aucune vitesse ne change de plus de `tolerance` ;
/// retourne le dernier plus grand changement.
///
/// Les groupes de contacts qui ne partagent aucun corps mobile sont répartis sur
/// les cœurs quand le calcul est long. Le résultat est le même au bit près que sur
/// un seul cœur.
pub(crate) fn iterate(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
) -> f64 {
    iterate_on(solids, constraints, tolerance, limit, cores())
}

fn cores() -> usize {
    static CORES: OnceLock<usize> = OnceLock::new();
    *CORES.get_or_init(|| std::thread::available_parallelism().map_or(1, usize::from))
}

fn iterate_on(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
    cores: usize,
) -> f64 {
    let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(solids)).collect();
    let mut change = 0.0;
    let remaining = limit.saturating_sub(ALONE);
    let split = cores > 1 && constraints.len().saturating_mul(remaining) >= WORTH;
    for pass in 0..limit {
        if split && pass == ALONE {
            let mut islands = islands(solids, constraints, &prepared);
            if islands.len() > 1 {
                share(&mut islands, tolerance, limit, cores);
                change = islands.iter().map(|i| i.change).fold(0.0, f64::max);
                for island in islands {
                    island.write_back(solids, constraints);
                }
                return change;
            }
        }
        change = pass_once(solids, constraints, &prepared, pass);
        if change <= tolerance {
            break;
        }
    }
    change
}

/// Contacts reliés par des corps mobiles, avec leur copie de ces corps.
struct Island {
    solids: Vec<Solid>,
    constraints: Vec<Constraint>,
    prepared: Vec<Prepared>,
    /// Rangs d'origine des corps et des contraintes.
    bodies: Vec<usize>,
    ranks: Vec<usize>,
    /// Passages déjà faits et plus grand changement du dernier.
    passes: usize,
    change: f64,
}

impl Island {
    /// Avance jusqu'au premier passage, à partir de `target`, où plus rien ne
    /// change de plus de `tolerance`.
    fn advance(&mut self, target: usize, tolerance: f64, limit: usize) {
        while self.passes < limit && (self.passes < target || self.change > tolerance) {
            self.change = pass_once(
                &mut self.solids,
                &mut self.constraints,
                &self.prepared,
                self.passes,
            );
            self.passes += 1;
        }
    }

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

/// Découpe après [`ALONE`] passages. Un corps fixe ne relie rien : aucune
/// impulsion ne le fait bouger.
fn islands(solids: &[Solid], constraints: &[Constraint], prepared: &[Prepared]) -> Vec<Island> {
    fn root(parents: &mut [usize], mut body: usize) -> usize {
        while parents[body] != body {
            parents[body] = parents[parents[body]];
            body = parents[body];
        }
        body
    }
    let movable = |body: usize| solids[body].inverse_mass > 0.0;
    let mut parents: Vec<usize> = (0..solids.len()).collect();
    for c in constraints {
        if movable(c.a) && movable(c.b) {
            let (a, b) = (root(&mut parents, c.a), root(&mut parents, c.b));
            parents[a] = b;
        }
    }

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
                passes: ALONE,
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

/// Mène tous les îlots au passage où le calcul sur un seul cœur se serait
/// arrêté : le premier où **tous** respectent la tolérance, sinon `limit`.
///
/// Chaque îlot avance jusqu'à son premier passage convergé à partir de la cible ;
/// la cible devient le plus avancé, et ceux qui sont restés derrière
/// reprennent. Aucun îlot ne peut dépasser le passage d'arrêt commun.
fn share(islands: &mut [Island], tolerance: f64, limit: usize, cores: usize) {
    // Les plus gros d'abord, puis chacun au groupe le moins chargé.
    let mut order: Vec<&mut Island> = islands.iter_mut().collect();
    order.sort_by_key(|island| std::cmp::Reverse(island.constraints.len()));
    let mut groups: Vec<(usize, Vec<&mut Island>)> = Vec::new();
    groups.resize_with(cores.min(order.len()), Default::default);
    for island in order {
        let group = groups
            .iter_mut()
            .min_by_key(|group| group.0)
            .expect("au moins un groupe");
        group.0 += island.constraints.len();
        group.1.push(island);
    }

    let mut target = ALONE + 1;
    loop {
        let run = |group: &mut Vec<&mut Island>| {
            for island in group {
                island.advance(target, tolerance, limit);
            }
        };
        std::thread::scope(|scope| {
            let (first, others) = groups.split_first_mut().expect("au moins un groupe");
            for (_, group) in others {
                scope.spawn(|| run(group));
            }
            run(&mut first.1);
        });
        let reached = groups
            .iter()
            .flat_map(|group| &group.1)
            .map(|island| island.passes)
            .max()
            .unwrap_or(target);
        let together = groups
            .iter()
            .flat_map(|group| &group.1)
            .all(|island| island.passes == reached);
        if together {
            return;
        }
        target = reached;
    }
}

/// Passages entre deux examens de l'ensemble des contacts.
const REVIEW: usize = 5;
/// Contraintes d'un groupe en dessous desquelles un fil à part ne vaut pas sa
/// création.
const SHARED: usize = 64;

/// Gauss-Seidel projeté pour les gros groupes serrés, où la plupart des
/// contacts ne poussent pas.
///
/// - Seuls les contacts **utiles** sont parcourus : ceux qui poussent ou sont
///   violés. Tous sont réexaminés tous les [`REVIEW`] passages.
/// - Ils sont parcourus **de proche en proche** à partir du décor fixe.
/// - Arrêt quand, sur **tous** les contacts, ni l'approche en trop ni, là où
///   l'on pousse, la séparation en trop ne dépassent `accuracy` (m/s), ou après
///   `limit` passages.
///
/// Retourne la pire approche en trop restante. Les groupes sans corps mobile
/// commun sont résolus séparément, sur plusieurs cœurs : le résultat ne dépend
/// pas de leur nombre.
pub(crate) fn iterate_useful(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    accuracy: f64,
    limit: usize,
) -> f64 {
    let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(solids)).collect();
    let mut islands = islands(solids, constraints, &prepared);
    let large = islands
        .iter()
        .filter(|i| i.constraints.len() >= SHARED)
        .count();
    let threads = if large > 1 { cores().min(large) } else { 1 };
    let solve = |island: &mut Island| {
        island.change = useful(
            &mut island.solids,
            &mut island.constraints,
            &island.prepared,
            accuracy,
            limit,
        );
    };
    if threads == 1 {
        islands.iter_mut().for_each(solve);
    } else {
        let mut groups: Vec<Vec<&mut Island>> = Vec::new();
        groups.resize_with(threads, Vec::new);
        let mut order: Vec<&mut Island> = islands.iter_mut().collect();
        order.sort_by_key(|island| std::cmp::Reverse(island.constraints.len()));
        for (rank, island) in order.into_iter().enumerate() {
            groups[rank % threads].push(island);
        }
        std::thread::scope(|scope| {
            for group in groups {
                scope.spawn(|| group.into_iter().for_each(solve));
            }
        });
    }
    let worst = islands.iter().map(|i| i.change).fold(0.0, f64::max);
    for island in islands {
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
    let mut active = Vec::with_capacity(order.len());
    for pass in 0..=limit {
        if pass % REVIEW == 0 || pass == limit {
            active.clear();
            let (mut lack, mut excess) = (0.0_f64, 0.0_f64);
            for &index in &order {
                let c = &constraints[index];
                let missing = c.target - c.relative(solids).dot(c.normal);
                lack = lack.max(missing);
                if c.push > 0.0 {
                    excess = excess.max(-missing);
                }
                if c.push > 0.0 || missing > 0.0 {
                    active.push(index);
                }
            }
            if (lack <= accuracy && excess <= accuracy) || pass == limit {
                return lack;
            }
        }
        let count = active.len();
        for step in 0..count {
            let index = active[if pass.is_multiple_of(2) {
                step
            } else {
                count - 1 - step
            }];
            let c = &mut constraints[index];
            let values = &prepared[index];
            let relative = c.relative(solids).dot(c.normal);
            let total = (c.push + (c.target - relative) / values.response).max(0.0);
            let applied = total - c.push;
            c.push = total;
            c.apply(solids, c.normal * applied);
            if c.friction > 0.0 && (c.push > 0.0 || c.drag != DVec3::ZERO) {
                c.rub(solids, values);
            }
        }
    }
    0.0
}

/// Rebond selon **Poisson** : après la compression résolue par [`iterate`], on
/// rend à chaque point une fraction de l'impulsion qu'il a reçue, puis on
/// empêche de nouveaux rapprochements. Pour un seul point c'est la loi
/// `v⁺ = -e v⁻` ; à plusieurs points, contrairement à viser `-e v⁻` en chacun,
/// cela ne crée pas d'énergie.
pub(crate) fn rebound(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
) {
    if !constraints
        .iter()
        .any(|c| c.restitution > 0.0 && c.push > 0.0)
    {
        return;
    }
    for c in constraints.iter() {
        c.apply(solids, c.normal * (c.restitution * c.push));
    }
    // Nouvelle passe : les cumuls repartent de zéro, rien n'est repris.
    let kept: Vec<(f64, DVec3)> = constraints.iter().map(|c| (c.push, c.drag)).collect();
    for c in constraints.iter_mut() {
        c.push = 0.0;
        c.drag = DVec3::ZERO;
    }
    iterate(solids, constraints, tolerance, limit);
    for (c, (push, drag)) in constraints.iter_mut().zip(kept) {
        c.push += push * (1.0 + c.restitution);
        c.drag += drag;
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::Sphere;

    /// Piles indépendantes de corps tombant sur un même sol fixe, de masses très
    /// différentes et avec frottement : assez longues à résoudre pour être
    /// réparties.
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
            iterate_on(&mut all, &mut every, 0.0, 4_000, 1);
            let allowed = f64::max(1e-3, missing(&all, &every));
            let (mut solids, mut constraints) = piles(&[4, 6, 3, 5, 2], friction);
            let worst = iterate_useful(&mut solids, &mut constraints, 1e-3, 4_000);
            let lack = missing(&solids, &constraints);
            assert_eq!(worst.to_bits(), lack.to_bits());
            assert!(lack <= allowed, "{friction} : {lack} pour {allowed}");
            assert!(
                constraints
                    .iter()
                    .all(|c| c.push >= 0.0 && c.drag.length() <= c.friction * c.push + 1e-12)
            );
            // Même résultat, groupe par groupe ou d'un seul tenant.
            let (mut again, mut repeated) = piles(&[4, 6, 3, 5, 2], friction);
            iterate_useful(&mut again, &mut repeated, 1e-3, 4_000);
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
            let expected = iterate_on(&mut alone, &mut alone_c, tolerance, limit, 1);
            assert!(alone_c.len() * (limit - ALONE) >= WORTH);
            for cores in [2, 3, 8] {
                let (mut solids, mut constraints) = piles(heights, friction);
                let found = iterate_on(&mut solids, &mut constraints, tolerance, limit, cores);
                assert_eq!(found.to_bits(), expected.to_bits(), "{tolerance} {limit}");
                assert_eq!(bits(&solids, &constraints), bits(&alone, &alone_c));
            }
            if expected <= tolerance {
                converged += 1;
            } else {
                capped += 1;
            }
        }
        assert!(capped > 0 && converged > 0, "{capped} {converged}");
    }
}
