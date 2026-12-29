//! Fin des chocs : les corps qui se sont heurtés s'installent dans leurs appuis.

use super::*;

/// Écarts entre pièces à partir desquels plusieurs fils les calculent.
const SHARED_GAPS: usize = 32;

/// Dernière étape des contacts (Guendelman, Bridson et Fedkiw 2003, section 8) :
/// les paires qui se recouvriraient à la position de fin de pas, après les
/// appuis, les chocs et les groupes serrés. Après un choc, le contact qui
/// persiste jusqu'à la fin du pas est un appui.
///
/// Chaque point qui se recouvrirait voit son approche réduite juste assez pour
/// finir au contact (restitution nulle), jamais au-delà : rien ne pousse les
/// corps l'un hors de l'autre. La position de fin suit ensuite la nouvelle
/// vitesse sur la durée qui restait après le dernier choc (`last`, `None` pour
/// un corps qui n'en a pas eu ou que `unjam` a repris). Sans cela, la gravité
/// du reste du pas enfonce le corps, ou un coin amené par la rotation entre
/// dans un voisin, et `separate` le ressort en créant de l'énergie.
pub(super) fn settle(
    items: &[Item<'_>],
    solids: &mut [Solid],
    (last, oriented): (&[Option<f64>], &[DQuat]),
    (radii, gained): (&[f64], &[f64]),
    (time_step, effort): (f64, Effort),
    gaps: &mut Gaps,
    log: &mut Log,
) {
    // Durée restante après le dernier choc, sur laquelle la vitesse finale agit.
    let spans: Vec<f64> = last
        .iter()
        .map(|time| (1.0 - time.unwrap_or(0.0)) * time_step)
        .collect();
    let turned: Vec<DQuat> = solids
        .iter()
        .map(|s| {
            s.turned.unwrap_or_else(|| {
                (DQuat::from_scaled_axis(s.angular * time_step) * s.orientation).normalize()
            })
        })
        .collect();
    let starts: Vec<(DMat3, DVec3)> = solids
        .iter()
        .map(|s| (s.inverse_inertia, s.angular))
        .collect();
    // Vitesses, position et orientation de fin, avant cette étape.
    let mut base: Vec<(DVec3, DVec3, DVec3, DQuat)> = solids
        .iter()
        .zip(turned)
        .map(|(s, turned)| (s.velocity, s.angular, s.end, turned))
        .collect();
    // Orientation au dernier choc : la rotation du reste du pas en repart. Les
    // impulsions sont calculées avec l'inertie de cette orientation, à moment
    // cinétique égal ; la rotation sans couple qui suit conserve alors
    // exactement leur énergie de rotation, même pour un corps non sphérique.
    // Seuls les corps repris par cette étape sont convertis : la conversion de
    // tous coûtait un tiers de l'étape dans une scène calme (mesuré).
    let mut lasts: Vec<Option<DQuat>> = vec![None; solids.len()];
    let mut frame = |solids: &mut [Solid], base: &mut [(DVec3, DVec3, DVec3, DQuat)], i: usize| {
        if lasts[i].is_some() {
            return;
        }
        let s = &mut solids[i];
        // Un corps non sphérique ne tourne pas à vitesse angulaire constante :
        // son orientation au dernier choc vient du balayage.
        let last = if anisotropic(s.inverse_inertia) {
            oriented[i]
        } else {
            (DQuat::from_scaled_axis(-s.angular * spans[i]) * base[i].3).normalize()
        };
        lasts[i] = Some(last);
        if s.inverse_inertia.determinant() != 0.0 {
            let rotation = DMat3::from_quat(last * s.orientation.conjugate());
            let momentum = s.inverse_inertia.inverse() * s.angular;
            s.inverse_inertia = rotation * s.inverse_inertia * rotation.transpose();
            s.angular = s.inverse_inertia * momentum;
            base[i].1 = s.angular;
        }
    };
    // Part des vitesses due aux rebonds : l'instant du choc n'est pas connu,
    // il est pris en fin de pas, où le rebond ne déplace encore rien. Placé
    // plus tôt, il finirait le corps trop haut et créerait de l'énergie.
    let mut bounced = vec![(DVec3::ZERO, DVec3::ZERO); solids.len()];
    // Position et orientation de fin prévues, pour chercher les recouvrements :
    // la vitesse nouvelle agit sur la durée restante, rebonds exceptés.
    let ends = |solids: &[Solid],
                base: &[(DVec3, DVec3, DVec3, DQuat)],
                bounced: &[(DVec3, DVec3)]|
     -> Vec<(DVec3, DQuat)> {
        solids
            .iter()
            .zip(base)
            .zip(&spans)
            .zip(bounced)
            .map(
                |(((s, &(velocity, angular, end, turned)), &span), &(linear, spin))| {
                    (
                        end + (s.velocity - velocity - linear) * span,
                        (DQuat::from_scaled_axis((s.angular - angular - spin) * span) * turned)
                            .normalize(),
                    )
                },
            )
            .collect()
    };
    // Toutes les paires qui se recouvriraient en fin de pas (Guendelman et
    // al. 2003, section 8). Un corps qui a subi un choc, ici ou pendant le
    // balayage, est repris dès qu'il touche ; les autres contacts sont des
    // appuis déjà résolus, repris seulement s'ils se recouvrent vraiment : les
    // reprendre au contact changerait leurs vitesses à chaque pas, et les piles
    // ne s'endormiraient plus.
    let mut struck: Vec<bool> = last.iter().map(Option::is_some).collect();
    let mut constraints: Vec<Constraint> = Vec::new();
    let mut known = BTreeSet::new();
    // Les vitesses changent : de nouvelles paires peuvent apparaître.
    for _ in 0..4 {
        let at_end = ends(solids, &base, &bounced);
        let boxes: Vec<Bounds> = items
            .iter()
            .map(|item| {
                let s = &solids[item.body];
                let radius = radii[item.body];
                let turning = (radius * s.angular.length() * time_step).min(2.0 * radius);
                item.bounds.swept(
                    s.start,
                    at_end[item.body].0,
                    turning + 1e-6 * item.bounds.size().min(1.0),
                )
            })
            .collect();
        let old = constraints.len();
        // Impulsions des tours précédents, dont les rebonds sont déjà rendus.
        let settled: Vec<(f64, DVec3)> = constraints.iter().map(|c| (c.push, c.drag)).collect();
        let mut pairs = candidates(items, solids, &boxes);
        pairs.retain(|pair| !known.contains(pair));
        // Les positions de fin ne changent pas pendant ce tour : les écarts sont
        // indépendants.
        let placed = |&(first, second): &(usize, usize)| {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (at_end[p.body], at_end[q.body]);
            (p.at(a.0, a.1), q.at(b.0, b.1))
        };
        // Aucun contact n'est retenu au-delà de cet écart : voir `limit` plus bas.
        pairs.retain(|pair| {
            let (on_a, on_b) = placed(pair);
            let touching = 1e-6 * geometry::scale(on_a.size, on_b.size);
            !gaps.ways().apart(on_a, on_b, touching)
        });
        let distances = gaps.compute().map_from(SHARED_GAPS, pairs.len(), |i| {
            let (on_a, on_b) = placed(&pairs[i]);
            geometry::gap(on_a, on_b)
        });
        for (pair, gap) in pairs.iter().zip(&distances) {
            let (on_a, on_b) = placed(pair);
            gaps.ways_mut().learn(on_a, on_b, *gap);
        }
        for (&(first, second), gap) in pairs.iter().zip(distances) {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (p.body, q.body);
            let (on_a, on_b) = (
                p.at(at_end[a].0, at_end[a].1),
                q.at(at_end[b].0, at_end[b].1),
            );
            let touching = 1e-6 * geometry::scale(p.size, q.size);
            // Un recouvrement que [`separate`] a toléré au pas précédent n'est pas
            // un choc : repris ici à chaque pas, il tenait éveillés pour toujours
            // des corps immobiles.
            let limit = if struck[a] || struck[b] {
                touching
            } else {
                -touching.max(2.0 * effort.slop * geometry::scale(p.size, q.size))
            };
            let Some(found) = gap
                .filter(|gap| gap.distance <= limit)
                .and_then(|gap| manifold(gap, on_a, on_b, touching))
            else {
                continue;
            };
            known.insert((first, second));
            frame(solids, &mut base, a);
            frame(solids, &mut base, b);
            let span = spans[a].min(spans[b]);
            for point in found.points {
                let mut c = Constraint::new(
                    solids,
                    (a, b),
                    point.position,
                    (at_end[a].0, at_end[b].0),
                    found.normal,
                );
                c.touch(solids, (p.part, q.part));
                // Vitesse normale qui amène ce point au contact en fin de pas.
                let normal_speed = c.relative(solids).dot(c.normal);
                c.target = (normal_speed - point.gap.min(0.0) / span).min(0.0);
                // Plus rapide qu'un appui : un choc que le balayage n'a pas vu
                // (la rotation a ramené ce point), il rebondit comme dans
                // `collide`.
                if -normal_speed > RESTING * gained[a].max(gained[b]) {
                    c.restitution = solids[a]
                        .collider
                        .restitution
                        .min(solids[b].collider.restitution);
                }
                constraints.push(c);
            }
        }
        if constraints.len() == old {
            break;
        }
        // Un choc élastique doit rendre toute son énergie : même précision que
        // `collide`. Sinon, ce sont des appuis : même effort que `rest`. À
        // pleine précision, un tas de 60 cubes passait ici le double du temps
        // de tout le reste du pas (mesuré). Tolérances groupe par groupe ; les
        // groupes sans nouvelle contrainte ne sont pas repris.
        let elastic_limit = effort.elastic.max(effort.iterations);
        let elastic = Tolerance::Speed(1e-13);
        let most = gained.iter().copied().fold(0.0, f64::max);
        let tolerance = Tolerance::Settling {
            elastic: 1e-13,
            resting: (1e-8, gained, most),
            limit: effort.iterations,
        };
        iterate_from(
            gaps.compute(),
            solids,
            &mut constraints,
            tolerance,
            elastic_limit,
            &settled,
        );
        // Position : chaque point finit au contact. Vitesse : un choc arrête
        // toute l'approche, puis rend la part élastique.
        let stopped: Vec<(DVec3, DVec3)> = solids.iter().map(|s| (s.velocity, s.angular)).collect();
        if constraints[old..].iter().any(|c| c.restitution > 0.0) {
            for c in constraints[old..]
                .iter_mut()
                .filter(|c| c.restitution > 0.0)
            {
                c.target = 0.0;
            }
            iterate_from(
                gaps.compute(),
                solids,
                &mut constraints,
                Tolerance::ElasticOnly(&elastic, effort.iterations),
                elastic_limit,
                &settled,
            );
        }
        rebound(
            gaps.compute(),
            solids,
            &mut constraints,
            elastic,
            (elastic_limit, effort.iterations),
            &settled,
        );
        for ((total, s), (velocity, angular)) in bounced.iter_mut().zip(solids.iter()).zip(stopped)
        {
            total.0 += s.velocity - velocity;
            total.1 += s.angular - angular;
        }
        for c in constraints.iter().filter(|c| c.push > 0.0) {
            struck[c.a] = true;
            struck[c.b] = true;
        }
    }
    if !constraints.is_empty() {
        log.record(solids, &constraints, true);
        let at_end = ends(solids, &base, &bounced);
        for (i, (s, (end, _))) in solids.iter_mut().zip(at_end).enumerate() {
            let (velocity, angular, _, _) = base[i];
            if s.inverse_mass == 0.0 || (s.velocity == velocity && s.angular == angular) {
                continue;
            }
            s.end = end;
            // Orientation de fin : depuis celle du dernier choc, à moment
            // cinétique constant sur la durée restante (rotation sans couple).
            // Tournée à vitesse angulaire constante, un corps non sphérique
            // changerait d'énergie de rotation (`1,9e-4` de l'énergie d'un choc
            // élastique à 100 m/s, mesuré).
            // Un corps dont la vitesse a changé a été repris, donc converti.
            if let Some(last) = lasts[i].filter(|_| s.inverse_inertia.determinant() != 0.0) {
                let axes = DMat3::from_quat(s.orientation);
                let mut spin = Spin {
                    orientation: last,
                    momentum: s.inverse_inertia.inverse() * s.angular,
                    inverse_inertia: axes.transpose() * starts[i].0 * axes,
                };
                spin.turn(spans[i]);
                s.turned = Some(spin.orientation);
            }
        }
    }
    // Retour à l'inertie du début du pas, à moment cinétique égal ; un corps
    // que cette étape n'a pas touché retrouve exactement sa vitesse.
    for ((s, (inertia, angular)), &(_, unchanged, _, _)) in solids.iter_mut().zip(starts).zip(&base)
    {
        if s.angular == unchanged {
            s.angular = angular;
        } else {
            let momentum = s.inverse_inertia.inverse() * s.angular;
            s.angular = inertia * momentum;
        }
        s.inverse_inertia = inertia;
    }
}
