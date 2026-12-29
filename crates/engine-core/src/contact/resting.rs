//! Appuis : contacts qui durent tout le pas, résolus ensemble.

use super::*;

/// Appuis : tous résolus ensemble par impulsions successives.
///
/// Un contact est « au repos » si le rapprochement des centres ne dépasse pas ce
/// que les forces ont ajouté pendant le pas ; au-delà, c'est un choc, traité par
/// le balayage. Un point qui se précipite à cause de la seule **rotation** et
/// qui est déjà à portée rebondit ici ; plus loin, le balayage, qui suit la
/// rotation, le voit.
#[allow(clippy::too_many_arguments)]
pub(super) fn rest(
    items: &[Item<'_>],
    solids: &mut [Solid],
    (radii, reach): (&[f64], &[f64]),
    gained: &[f64],
    (time_step, iterations): (f64, usize),
    previous: &Impulses,
    gaps: &mut Gaps,
    log: &mut Log,
) -> (Impulses, Vec<bool>, bool, Vec<(usize, usize)>) {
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
        return (Impulses::new(), vec![false; solids.len()], true, Vec::new());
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
    let mut fast = Vec::new();
    let mut pairs = candidates(items, solids, &boxes);
    // Les paires certainement plus écartées que la marge calculée plus bas.
    pairs.retain(|&(first, second)| {
        let (p, q) = (items[first], items[second]);
        let gain = gained[p.body].max(gained[q.body]);
        let slack = 1e-9 * geometry::scale(p.size, q.size);
        let margin = (RESTING * gain + spin[p.body] + spin[q.body]) * time_step + slack;
        let (on_a, on_b) = at_start(items, solids, (first, second));
        !gaps.ways().apart(on_a, on_b, margin)
    });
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
            .map(|gap| passing(gap, (&p, &q), solids, time_step))
            .and_then(|gap| manifold(gap, on_a, on_b, margin))
        else {
            continue;
        };
        let threshold = RESTING * gain + slack / time_step;
        let centers = (a.start, b.start);
        if -found.normal.dot(a.velocity - b.velocity) > threshold {
            fast.push((p.body.min(q.body), p.body.max(q.body)));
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
            c.touch(solids, (p.part, q.part));
            if let Some((push, drag)) = recall(previous, &key, &c, (p, q)) {
                (c.push, c.drag) = (push, drag);
            }
            constraints.push(c);
            owners.push(key);
        }
    }

    let untouched: Vec<(DVec3, DVec3)> = solids.iter().map(|s| (s.velocity, s.angular)).collect();
    for c in &constraints {
        c.apply(solids, c.normal * c.push + c.drag);
    }
    // Tolérance de chaque groupe : `1e-8` de la plus grande vitesse gagnée par
    // ses corps pendant le pas (forces ou rotation), pas de celle de la scène.
    let scales: Vec<f64> = gained.iter().zip(&spin).map(|(g, s)| g.max(*s)).collect();
    let tolerance = Tolerance::Scaled(1e-8, &scales, largest);
    let residual = iterate(
        gaps.compute(),
        solids,
        &mut constraints,
        tolerance,
        iterations,
    );
    rebound(
        gaps.compute(),
        solids,
        &mut constraints,
        tolerance,
        (iterations, iterations),
        &[],
    );
    // Au-delà d'un millième de la vitesse gagnée par pas, l'écart est signalé.
    let converged = residual <= 1e5;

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
    fast.sort_unstable();
    fast.dedup();
    (kept, held, converged, fast)
}
