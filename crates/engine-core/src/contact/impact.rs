//! Résolution d'un choc à l'instant du contact.

use super::*;

/// Impulsions d'un choc, à l'instant `now` du pas. `None` si aucun point n'a
/// besoin d'impulsion.
#[allow(clippy::too_many_arguments)]
pub(super) fn collide(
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
) -> Option<()> {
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
            c.touch(solids, parts);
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
    let tolerance = Tolerance::Fixed(1e-13 * fastest);
    iterate(
        gaps.compute(),
        solids,
        &mut constraints,
        tolerance,
        ITERATIONS,
    );
    rebound(
        gaps.compute(),
        solids,
        &mut constraints,
        tolerance,
        (ITERATIONS, ITERATIONS),
        &[],
    );
    for body in [a, b] {
        let later = forced[body] * (1.0 - now);
        solids[body].velocity += later;
    }
    log.record(solids, &constraints, true);
    log.bounces(&constraints);
    // Les centres peuvent se rapprocher alors que la rotation éloigne les points.
    constraints.iter().any(|c| c.push > 0.0).then_some(())
}
