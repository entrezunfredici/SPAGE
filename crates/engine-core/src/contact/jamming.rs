//! Groupes trop serrés pour les chocs successifs, résolus d'un bloc.

use super::*;

/// Précision demandée aux groupes serrés, relative à la plus grande vitesse.
pub(super) const JAM_ACCURACY: f64 = 1e-4;

/// Ce que le balayage n'a pas pu suivre.
pub(super) struct Jam {
    pub(super) arrested: Vec<bool>,
    /// Instant (de 0 à 1) du dernier choc de chaque corps ; `None` sans choc.
    pub(super) last: Vec<Option<f64>>,
    /// Paires de corps mobiles qui se sont choquées pendant le pas.
    pub(super) impacts: Vec<(usize, usize)>,
    /// Orientation de chaque corps à son dernier choc (au début du pas sans
    /// choc).
    pub(super) oriented: Vec<DQuat>,
}

/// Les contacts trop serrés pour être suivis un par un sont résolus d'un bloc.
///
/// Tous les corps reliés par un choc à un corps arrêté reprennent leur vitesse
/// d'avant le balayage, puis chaque paire proche reçoit la contrainte « fermer
/// l'écart au plus ». Les rebonds de ce groupe sont perdus pour ce pas. Un
/// blocage qui dure repart des impulsions du pas précédent.
#[allow(clippy::too_many_arguments)]
pub(super) fn unjam(
    items: &[Item<'_>],
    solids: &mut [Solid],
    jam: &Jam,
    before: &[(DVec3, DVec3)],
    time_step: f64,
    previous: &Impulses,
    gaps: &mut Gaps,
    log: &mut Log,
) -> (Impulses, bool, Vec<bool>) {
    let mut grouped = jam.arrested.clone();
    if !grouped.contains(&true) {
        return (Impulses::new(), true, grouped);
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
    let mut residual = 0.0_f64;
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
                .map(|gap| passing(gap, (&p, &q), solids, time_step))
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
                c.touch(solids, (p.part, q.part));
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
        // Précision relative à la plus grande vitesse du groupe, pas de la scène.
        // Un groupe déjà résolu à un tour précédent, sans nouvelle contrainte,
        // n'est pas repris ; son écart est gardé (au pire, un groupe rejoint plus
        // tard et résolu alors est encore compté comme non convergé).
        residual = residual.max(iterate_useful(
            gaps.compute(),
            solids,
            &mut constraints,
            Tolerance::Speed(JAM_ACCURACY),
            ITERATIONS,
            old,
        ));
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
    // Écart d'au plus `1e-3` de la vitesse : dix fois la précision demandée.
    (kept, residual <= 10.0, moved)
}
