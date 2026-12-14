//! Impulsions de contact avec rotation et frottement de Coulomb.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use glam::{DMat3, DQuat, DVec3};

use crate::{Collider, Compute};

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

/// Gauss-Seidel projeté : impulsions successives et cumulées. La normale ne tire
/// jamais ; le frottement reste dans le cône `|Pt| ≤ μ Pn`.
///
/// S'arrête quand plus aucune vitesse ne change de plus de `tolerance` ;
/// retourne le dernier plus grand changement.
///
/// Passé [`BURST`] passes, où la plupart des résolutions ont fini, chaque **groupe** de contacts sans corps mobile commun
/// est mené seul à la même tolérance ([`converge`]) : un groupe difficile ne fait
/// plus travailler les autres, et la résolution exacte ne voit que lui. Les
/// groupes sont répartis sur les cœurs ; le résultat est le même au bit près quel
/// que soit leur nombre.
pub(crate) fn iterate(
    compute: &Compute,
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
) -> f64 {
    let prepared: Vec<Prepared> = constraints.iter().map(|c| c.prepare(solids)).collect();
    let change = passes(solids, constraints, &prepared, tolerance, limit.min(BURST));
    if change <= tolerance || limit <= BURST {
        return change;
    }
    // Un choc entre deux corps n'a qu'un groupe : inutile de parcourir la scène.
    let pair = |c: &Constraint| (c.a, c.b);
    let single = constraints.iter().all(|c| pair(c) == pair(&constraints[0]));
    let mut islands = if single {
        Vec::new()
    } else {
        islands(solids, constraints, &prepared)
    };
    if islands.len() <= 1 {
        return converge(
            solids,
            constraints,
            &prepared,
            change,
            tolerance,
            limit,
            DENSE,
        );
    }
    // Dans une grande scène, seuls les petits groupes ont droit à la résolution
    // exacte : un gros amas y passerait des secondes sans converger (voir GROUP).
    let dense = if unknowns(constraints, &Held::none(constraints)).len() <= DENSE {
        DENSE
    } else {
        GROUP
    };
    let solve = |island: &mut Island| {
        island.change = converge(
            &mut island.solids,
            &mut island.constraints,
            &island.prepared,
            change,
            tolerance,
            limit,
            dense,
        );
    };
    if constraints.len() >= SHARED {
        compute.for_each_mut_from(2, &mut islands, |_, island| solve(island));
    } else {
        islands.iter_mut().for_each(solve);
    }
    let worst = islands.iter().map(|i| i.change).fold(0.0, f64::max);
    for island in islands {
        island.write_back(solids, constraints);
    }
    worst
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
/// La même limite pour chaque groupe d'une scène qui, d'un bloc, dépasse
/// [`DENSE`]. Mesuré sur 60 cubes versés : au-delà de 600 inconnues, tous les
/// appels épuisaient leurs [`ROUNDS`] essais, en 4 à 6 s. Une tour de 10 cubes en
/// a 120.
const GROUP: usize = DENSE / 2;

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
    let mut progress = false;
    for _ in 0..ROUNDS {
        let unknowns = unknowns(constraints, &held);
        let n = unknowns.len();
        if n == 0 || n > dense {
            return false;
        }
        let Some(delta) = solve_dense(solids, constraints, &unknowns) else {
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
fn unknowns(constraints: &[Constraint], held: &Held) -> Vec<(usize, DVec3)> {
    let mut unknowns: Vec<(usize, DVec3)> = Vec::new();
    for (index, c) in constraints.iter().enumerate() {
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

/// Essais d'ensemble actif avant d'y renoncer.
const ROUNDS: usize = 60;

/// Résout `A Δ = b` pour les `unknowns` : impulsion selon chaque direction qui
/// amène la vitesse normale à la cible et annule le glissement.
fn solve_dense(
    solids: &[Solid],
    constraints: &[Constraint],
    unknowns: &[(usize, DVec3)],
) -> Option<Vec<f64>> {
    let n = unknowns.len();
    // Effet, selon `di` en `ci`, d'une impulsion `dj` en `cj`.
    let coupling = |ci: &Constraint, di: DVec3, cj: &Constraint, dj: DVec3| {
        let mut sum = 0.0;
        for (bi, si, ri) in [(ci.a, 1.0, ci.arm_a), (ci.b, -1.0, ci.arm_b)] {
            for (bj, sj, rj) in [(cj.a, 1.0, cj.arm_a), (cj.b, -1.0, cj.arm_b)] {
                if bi != bj {
                    continue;
                }
                let body = &solids[bi];
                sum += si
                    * sj
                    * (body.inverse_mass * di.dot(dj)
                        + ri.cross(di).dot(body.inverse_inertia * rj.cross(dj)));
            }
        }
        sum
    };
    let mut matrix = vec![0.0; n * n];
    for (row, &(i, di)) in unknowns.iter().enumerate() {
        for (column, &(j, dj)) in unknowns.iter().enumerate().take(row + 1) {
            let value = coupling(&constraints[i], di, &constraints[j], dj);
            matrix[row * n + column] = value;
            matrix[column * n + row] = value;
        }
    }
    let mut rhs: Vec<f64> = unknowns
        .iter()
        .map(|&(i, d)| {
            let c = &constraints[i];
            let goal = if d == c.normal { c.target } else { 0.0 };
            goal - c.relative(solids).dot(d)
        })
        .collect();
    // Cholesky `L Lᵀ`, en place dans le triangle inférieur.
    for k in 0..n {
        let diagonal = matrix[k * n + k];
        let mut pivot = diagonal * (1.0 + 1e-9);
        for m in 0..k {
            pivot -= matrix[k * n + m].powi(2);
        }
        if pivot <= diagonal * 1e-12 || pivot.is_nan() {
            return None;
        }
        let root = pivot.sqrt();
        matrix[k * n + k] = root;
        for i in k + 1..n {
            let mut value = matrix[i * n + k];
            for m in 0..k {
                value -= matrix[i * n + m] * matrix[k * n + m];
            }
            matrix[i * n + k] = value / root;
        }
    }
    for i in 0..n {
        for m in 0..i {
            rhs[i] -= matrix[i * n + m] * rhs[m];
        }
        rhs[i] /= matrix[i * n + i];
    }
    for i in (0..n).rev() {
        for m in i + 1..n {
            rhs[i] -= matrix[m * n + i] * rhs[m];
        }
        rhs[i] /= matrix[i * n + i];
    }
    rhs.iter().all(|d| d.is_finite()).then_some(rhs)
}

/// Au plus `limit` passages, jusqu'à ce que rien ne change de plus de
/// `tolerance` ; retourne le dernier plus grand changement.
fn passes(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    prepared: &[Prepared],
    tolerance: f64,
    limit: usize,
) -> f64 {
    let mut change = 0.0;
    for pass in 0..limit {
        change = pass_once(solids, constraints, prepared, pass);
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
/// - Ils sont parcourus **de proche en proche** à partir du décor fixe.
/// - Arrêt quand, sur **tous** les contacts, ni l'approche en trop ni, là où
///   l'on pousse, la séparation en trop ne dépassent `accuracy` (m/s), ou après
///   `limit` passages.
///
/// Retourne la pire approche en trop restante. Les groupes sans corps mobile
/// commun sont résolus séparément, sur plusieurs cœurs : le résultat ne dépend
/// pas de leur nombre.
pub(crate) fn iterate_useful(
    compute: &Compute,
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
    let solve = |island: &mut Island| {
        island.change = useful(
            &mut island.solids,
            &mut island.constraints,
            &island.prepared,
            accuracy,
            limit,
        );
    };
    if large > 1 {
        compute.for_each_mut_from(2, &mut islands, |_, island| solve(island));
    } else {
        islands.iter_mut().for_each(solve);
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
    compute: &Compute,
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
    iterate(compute, solids, constraints, tolerance, limit);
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
            let prepared: Vec<Prepared> = every.iter().map(|c| c.prepare(&all)).collect();
            passes(&mut all, &mut every, &prepared, 0.0, 4_000);
            let allowed = f64::max(1e-3, missing(&all, &every));
            let (mut solids, mut constraints) = piles(&[4, 6, 3, 5, 2], friction);
            let worst = iterate_useful(&Compute::new(), &mut solids, &mut constraints, 1e-3, 4_000);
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
            iterate_useful(&Compute::new(), &mut again, &mut repeated, 1e-3, 4_000);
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
                tolerance,
                limit,
            );
            assert!(alone_c.len() >= SHARED || friction == 0.0);
            for cores in [2, 3, 8] {
                let (mut solids, mut constraints) = piles(heights, friction);
                let found = iterate(
                    &Compute::with_threads(cores).unwrap(),
                    &mut solids,
                    &mut constraints,
                    tolerance,
                    limit,
                );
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

    /// Un groupe ne dépend pas des autres : résolu avec eux ou seul, mêmes bits.
    #[test]
    fn a_group_is_solved_as_if_it_were_alone() {
        let heights = [12, 30, 7];
        let solve = |heights: &[usize]| {
            let (mut solids, mut constraints) = piles(heights, 0.5);
            iterate(&Compute::new(), &mut solids, &mut constraints, 1e-9, 4_000);
            (solids, constraints)
        };
        let (together, _) = solve(&heights);
        for count in 1..=heights.len() {
            let (some, _) = solve(&heights[..count]);
            let shared = &together[..some.len()];
            assert_eq!(bits(&some, &[]), bits(shared, &[]), "{count} piles");
        }
    }
}
