//! Écartement des recouvrements restants en fin de pas.

use super::*;

/// Écarte les recouvrements restants en **translation**, sans changer les vitesses :
/// tourner un corps change un peu son énergie de rotation. Seul un axe de travers dans son
/// trou, qu'aucune translation ne libère, est redressé ([`straighten`]). Retourne `false`
/// s'il en reste.
///
/// `pulls` donne, pour chaque corps, la direction des forces extérieures du pas
/// (unitaire, nulle sans force) : elle sert au repli de [`shock_separate`].
/// `pushed` reçoit les paires de corps écartées, avec doublons.
pub(crate) fn separate(
    solids: &mut [Solid],
    pulls: &[DVec3],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let items = pieces(solids, &colliders);
    let margin = |item: &Item<'_>| 0.1 * item.bounds.size().min(1.0);
    let mut clear = true;
    for _ in 0..SEARCHES {
        let from: Vec<DVec3> = solids.iter().map(|s| s.end).collect();
        let boxes: Vec<Bounds> = items
            .iter()
            .map(|item| {
                item.bounds
                    .swept(from[item.body], from[item.body], margin(item))
            })
            .collect();
        let pairs = candidates(&items, solids, &boxes);
        clear = separate_pairs(solids, pulls, &items, &pairs, effort, gaps, pushed);
        // Un corps poussé au-delà de sa marge a pu entrer dans un voisin absent
        // de la liste : elle est refaite.
        let strayed = items
            .iter()
            .any(|item| (solids[item.body].end - from[item.body]).length() > margin(item));
        if !strayed {
            break;
        }
    }
    clear
}

/// Vrai si un recouvrement dépasse `limit`, relatif à la taille des pièces.
pub(crate) fn deep(solids: &[Solid], limit: f64, gaps: &mut Gaps) -> bool {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let items = pieces(solids, &colliders);
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let end = solids[item.body].end;
            item.bounds.swept(end, end, 0.0)
        })
        .collect();
    let pairs: Vec<_> = candidates(&items, solids, &boxes)
        .into_iter()
        .map(|(first, second)| {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (&solids[p.body], &solids[q.body]);
            let limit = limit * geometry::scale(p.size, q.size);
            let places = (p.at(a.end, a.orientation), q.at(b.end, b.orientation));
            (places, limit)
        })
        .filter(|&((on_a, on_b), limit)| !gaps.ways().apart(on_a, on_b, -limit))
        .collect();
    gaps.prepare(pairs.iter().map(|&(places, _)| places));
    pairs.into_iter().any(|((on_a, on_b), limit)| {
        gaps.gap(on_a, on_b)
            .is_some_and(|gap| gap.distance < -limit)
    })
}

/// Recouvrement, relatif à la taille des pièces, au-delà duquel une rotation du pas
/// peut être annulée ([`untwist`]).
const TWIST: f64 = 1e-2;
/// Deux poussées unitaires sont opposées si leur produit scalaire est sous `-OPPOSED`.
const OPPOSED: f64 = 0.5;
/// Tours au plus de [`untwist`] : une rotation annulée peut en découvrir une autre.
const UNTWISTS: usize = 4;

/// Annule la rotation du pas des corps qu'elle enfonce **profondément** dans un
/// voisin : un morceau écrasé entre deux corps lourds, que les contacts n'ont pas
/// empêché de pivoter. [`separate`] ne tourne rien ; il devrait sinon soulever tout
/// ce qui repose dessus, sans que rien ne fournisse ce travail (`6,4 t` levées de
/// `4 cm` par un morceau de 30 kg : `14 kJ`, mesuré).
///
/// Seulement pour un corps **écrasé**, poussé de deux côtés opposés par des corps
/// plus lourds : un éclat libre qui touche le sol en tournant n'a qu'à reculer, et
/// lui rendre son orientation à chaque pas entretenait sa rotation (un bloc brisé
/// donnait 26 morceaux au lieu de 6).
///
/// `starts` : orientation au début du pas, `None` pour un corps à laisser. Un corps
/// n'est ramené que si cela retire au moins la moitié du recouvrement. Retourne les
/// corps ramenés.
pub(crate) fn untwist(
    solids: &mut [Solid],
    starts: &[Option<DQuat>],
    gaps: &mut Gaps,
) -> Vec<usize> {
    let mut undone = Vec::new();
    for _ in 0..UNTWISTS {
        let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
        let items = pieces(solids, &colliders);
        // Corde décrite par le point le plus éloigné, pour écarter à bas coût les
        // paires qu'aucune rotation n'a pu enfoncer.
        let radii = radii(&items, solids.len());
        let swing: Vec<f64> = (0..solids.len())
            .map(|k| match starts[k] {
                Some(start) if solids[k].inverse_mass > 0.0 => {
                    radii[k] * start.angle_between(solids[k].orientation)
                }
                _ => 0.0,
            })
            .collect();
        let boxes: Vec<Bounds> = items
            .iter()
            .map(|item| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, 0.0)
            })
            .collect();
        // Recouvrements profonds : paire, écart, et poussée que chacun y reçoit.
        let mut deep = Vec::new();
        for (first, second) in candidates(&items, solids, &boxes) {
            let (p, q) = (items[first], items[second]);
            let limit = TWIST * geometry::scale(p.size, q.size);
            let (a, b) = (&solids[p.body], &solids[q.body]);
            let (on_a, on_b) = (p.at(a.end, a.orientation), q.at(b.end, b.orientation));
            if swing[p.body] + swing[q.body] > limit
                && !gaps.ways().apart(on_a, on_b, -limit)
                && let Some(gap) = gaps.gap(on_a, on_b)
                && gap.distance < -limit
            {
                deep.push(((p, q), gap));
            }
        }
        // Écrasé : poussé de deux côtés opposés par des corps plus lourds que lui.
        // Un corps libre qui touche en tournant n'a qu'à reculer.
        let crushed = |body: usize| {
            let pushes = deep.iter().filter_map(|((p, q), gap)| {
                let (other, push) = match body {
                    _ if body == p.body => (q.body, gap.normal),
                    _ if body == q.body => (p.body, -gap.normal),
                    _ => return None,
                };
                (solids[other].inverse_mass < solids[body].inverse_mass).then_some(push)
            });
            let pushes: Vec<DVec3> = pushes.collect();
            pushes
                .iter()
                .any(|a| pushes.iter().any(|b| a.dot(*b) < -OPPOSED))
        };
        let mut back = Vec::new();
        for ((p, q), gap) in &deep {
            for (own, other) in [(p, q), (q, p)] {
                let Some(start) = starts[own.body].filter(|_| crushed(own.body)) else {
                    continue;
                };
                let (a, b) = (&solids[own.body], &solids[other.body]);
                let freed = gaps
                    .gap(own.at(a.end, start), other.at(b.end, b.orientation))
                    .map_or(0.0, |gap| gap.distance);
                if freed >= 0.5 * gap.distance {
                    back.push(own.body);
                }
            }
        }
        back.sort_unstable();
        back.dedup();
        back.retain(|body| !undone.contains(body));
        if back.is_empty() {
            break;
        }
        for &body in &back {
            if let Some(start) = starts[body] {
                solids[body].orientation = start;
            }
        }
        undone.extend(back);
    }
    undone
}

/// Recherches de paires voisines au plus, par appel de [`separate`].
const SEARCHES: usize = 4;

/// [`separate`] sur une liste de paires, groupe par groupe.
fn separate_pairs(
    solids: &mut [Solid],
    pulls: &[DVec3],
    items: &[Item<'_>],
    pairs: &[(usize, usize)],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    // Groupes de paires reliées par un corps mobile : chacun est séparé seul,
    // avec ses propres tours et son propre repli, comme s'il était seul dans la
    // scène (avant le 24 décembre 2026, un groupe difficile faisait passer toute
    // la scène au repli).
    let movable = |body: usize| solids[body].inverse_mass > 0.0;
    let mut parents: Vec<usize> = (0..solids.len()).collect();
    fn root(parents: &mut [usize], mut body: usize) -> usize {
        while parents[body] != body {
            parents[body] = parents[parents[body]];
            body = parents[body];
        }
        body
    }
    for &(first, second) in pairs {
        let (a, b) = (items[first].body, items[second].body);
        if movable(a) && movable(b) {
            let (ra, rb) = (root(&mut parents, a), root(&mut parents, b));
            parents[ra] = rb;
        }
    }
    let mut groups: Vec<Vec<(usize, usize)>> = Vec::new();
    let mut of_root: BTreeMap<usize, usize> = BTreeMap::new();
    for &(first, second) in pairs {
        let (a, b) = (items[first].body, items[second].body);
        let moving = if movable(a) { a } else { b };
        let head = root(&mut parents, moving);
        let number = *of_root.entry(head).or_insert_with(|| {
            groups.push(Vec::new());
            groups.len() - 1
        });
        groups[number].push((first, second));
    }
    let mut clear = true;
    for group in &groups {
        clear &= separate_group(solids, pulls, items, group, effort, gaps, pushed);
    }
    clear
}

/// [`separate`] sur un groupe de paires sans corps mobile commun avec les autres.
fn separate_group(
    solids: &mut [Solid],
    pulls: &[DVec3],
    items: &[Item<'_>],
    pairs: &[(usize, usize)],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    // Pour chaque paire, position relative des deux corps au dernier écart connu,
    // et cet écart. Ici rien ne tourne : une translation relative de `d` change
    // l'écart de deux convexes d'au plus `d`. Tant que cette borne exclut un
    // recouvrement, le calculer de nouveau donnerait la même réponse.
    let mut known: Vec<Option<(DVec3, f64)>> = vec![None; pairs.len()];
    let clears = |solids: &[Solid], (p, q): (&Item<'_>, &Item<'_>), seen: &Option<(DVec3, f64)>| {
        seen.is_some_and(|(offset, distance)| {
            let moved = (solids[p.body].end - solids[q.body].end - offset).length();
            // La marge couvre l'arrondi de GJK et d'EPA.
            let margin = if moved > 0.0 { 1e-9 } else { 0.0 };
            distance - moved >= (margin - effort.slop) * geometry::scale(p.size, q.size)
        })
    };
    // Une direction connue qui sépare encore la paire donne une borne de l'écart sans le
    // calculer : elle suffit tant qu'elle exclut un recouvrement.
    let bound = |gaps: &Gaps, (on_a, on_b): (Piece<'_>, Piece<'_>), scale: f64| {
        let way = gaps.ways().of(on_a, on_b)?;
        let apart = geometry::along(on_a, on_b, way);
        (apart >= (1e-9 - effort.slop) * scale).then_some(apart)
    };
    for (&(first, second), seen) in pairs.iter().zip(&mut known) {
        let (p, q) = (items[first], items[second]);
        let (a, b) = (&solids[p.body], &solids[q.body]);
        let places = (p.at(a.end, a.orientation), q.at(b.end, b.orientation));
        let apart = bound(gaps, places, geometry::scale(p.size, q.size));
        *seen = apart.map(|apart| (a.end - b.end, apart));
    }
    // Pire recouvrement relatif des derniers tours, pour la séparation économe.
    let mut worsts = [f64::INFINITY; STALL_ROUNDS];
    for round in 0..effort.separations {
        gaps.prepare(
            pairs
                .iter()
                .zip(&known)
                .filter_map(|(&(first, second), seen)| {
                    let (p, q) = (items[first], items[second]);
                    let (a, b) = (&solids[p.body], &solids[q.body]);
                    let stale = !clears(solids, (&p, &q), seen);
                    let near = p
                        .bounds
                        .swept(a.end, a.end, 0.0)
                        .overlaps(&q.bounds.swept(b.end, b.end, 0.0));
                    (stale && near)
                        .then(|| (p.at(a.end, a.orientation), q.at(b.end, b.orientation)))
                }),
        );
        let mut clear = true;
        let mut worst = 0.0_f64;
        for (&(first, second), seen) in pairs.iter().zip(&mut known) {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (p.body, q.body);
            if clears(solids, (&p, &q), seen) {
                continue;
            }
            // Des boîtes disjointes n'ont pas de recouvrement à écarter.
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, 0.0)
            };
            if !place(&p).overlaps(&place(&q)) {
                continue;
            }
            let Some(gap) = gaps.gap(
                p.at(solids[a].end, solids[a].orientation),
                q.at(solids[b].end, solids[b].orientation),
            ) else {
                continue;
            };
            *seen = Some((solids[a].end - solids[b].end, gap.distance));
            let scale = geometry::scale(p.size, q.size);
            if gap.distance < -effort.slop * scale {
                clear = false;
                worst = worst.max(-gap.distance / scale);
                let inverse = solids[a].inverse_mass + solids[b].inverse_mass;
                let correction = gap.normal * (-gap.distance / inverse);
                let (to_a, to_b) = (
                    correction * solids[a].inverse_mass,
                    correction * solids[b].inverse_mass,
                );
                pushed.push((a, b));
                solids[a].end += to_a;
                solids[b].end -= to_b;
            }
        }
        if clear {
            return true;
        }
        if effort.economical {
            let slot = &mut worsts[round % STALL_ROUNDS];
            let stalled = worst > STALL_RATIO * *slot;
            *slot = worst;
            if stalled {
                break;
            }
        }
    }
    // Un axe de travers dans son trou est le cas courant, et [`project`] y passerait tout son
    // temps sans solution.
    effort.turning && straighten(solids, items, pairs, effort, gaps, pushed)
        || project(solids, items, pairs, effort, gaps, pushed)
        || shock_separate(solids, pulls, items, pairs, effort, gaps, pushed)
}

/// Résolutions d'ensemble au plus de [`project`], chacune avec les normales de la
/// précédente.
const PROJECTIONS: usize = 8;
/// Passages au plus d'une de ces résolutions.
const PROJECTION_PASSES: usize = 512;
/// Les mêmes budgets dans les gravats ([`Effort::rough`]) : un grand tas compte des milliers
/// de paires, dont moins de 1 % trop enfoncées, et les résoudre ensemble à fond prenait près
/// de la moitié du pas d'un effondrement.
const RUBBLE_PROJECTIONS: usize = 2;
const RUBBLE_PASSES: usize = 128;
/// Résolutions sans progrès avant d'abandonner : il n'y a sans doute pas de solution.
const PROJECTION_STALL: usize = 2;
/// Déplacement total au plus d'un corps, en fois le plus grand recouvrement de
/// départ. Entre deux faces presque parallèles et opposées, la seule solution est
/// de sortir la pièce par le côté, aussi loin que l'on veut : sans cette borne, un
/// morceau d'immeuble était envoyé à 25 m de haut.
const PROJECTION_REACH: f64 = 10.0;

/// Écarte **ensemble** toutes les paires d'un groupe que la séparation paire par
/// paire n'a pas défait : un éclat léger coincé entre deux corps lourds y recule
/// presque seul, d'un corps à l'autre.
///
/// On cherche les translations `x` qui minimisent `½ Σ m |x|²` sous
/// `n · (x_a - x_b) ≥ -d` pour chaque paire, `d` son écart et `n` sa normale. C'est
/// le problème des impulsions sans frottement, `x` jouant la vitesse : même
/// solveur. En translation, la séparation selon `n` est exactement linéaire et
/// minore l'écart : une solution ne laisse aucun recouvrement entre les paires
/// retenues. Les écarts sont relus ensuite, avec les nouveaux voisins.
///
/// Garde le meilleur état atteint, le départ compris ; `true` si plus rien ne se
/// recouvre.
fn project(
    solids: &mut [Solid],
    items: &[Item<'_>],
    pairs: &[(usize, usize)],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    let mut bodies: Vec<usize> = pairs
        .iter()
        .flat_map(|&(first, second)| [items[first].body, items[second].body])
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let rank = |body: usize| bodies.binary_search(&body).unwrap_or_default();
    let mut best = (f64::INFINITY, Vec::new());
    let mut reach = 0.0;
    let mut idle = 0;
    let from: Vec<DVec3> = bodies.iter().map(|&body| solids[body].end).collect();
    let mut most = 0.0;
    let (rounds, passes) = if effort.rough {
        (RUBBLE_PROJECTIONS, RUBBLE_PASSES)
    } else {
        (PROJECTIONS, PROJECTION_PASSES)
    };
    for round in 0..=rounds {
        // Voisins que le déplacement attendu, de l'ordre des recouvrements, peut
        // atteindre ; au premier tour, il n'est pas encore connu.
        let near = |&(first, second): &(usize, usize)| {
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, reach)
            };
            place(&items[first]).overlaps(&place(&items[second]))
        };
        let close: Vec<(usize, usize)> = pairs.iter().copied().filter(near).collect();
        let on = |&(first, second): &(usize, usize)| {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (&solids[p.body], &solids[q.body]);
            (p.at(a.end, a.orientation), q.at(b.end, b.orientation))
        };
        gaps.prepare(close.iter().map(on));
        let mut worst = 0.0_f64;
        let mut deepest = 0.0_f64;
        let mut finest = f64::INFINITY;
        let mut found = Vec::with_capacity(close.len());
        for pair in &close {
            let (on_a, on_b) = on(pair);
            let Some(gap) = gaps.gap(on_a, on_b) else {
                continue;
            };
            let (p, q) = (items[pair.0], items[pair.1]);
            let scale = geometry::scale(p.size, q.size);
            finest = finest.min(scale);
            deepest = deepest.max(-gap.distance);
            if gap.distance < -effort.slop * scale {
                worst = worst.max(-gap.distance / scale);
            }
            found.push(((p.body, q.body), gap));
        }
        if worst < best.0 {
            best = (worst, bodies.iter().map(|&body| solids[body].end).collect());
            idle = 0;
        } else {
            idle += 1;
        }
        if worst == 0.0 {
            return true;
        }
        if round == rounds || idle == PROJECTION_STALL {
            break;
        }
        if round == 0 {
            most = PROJECTION_REACH * deepest;
        }
        reach = 2.0 * deepest;
        let mut moves: Vec<Solid> = bodies
            .iter()
            .map(|&body| Solid {
                velocity: DVec3::ZERO,
                angular: DVec3::ZERO,
                inverse_inertia: DMat3::ZERO,
                ..solids[body].clone()
            })
            .collect();
        let mut constraints: Vec<Constraint> = found
            .into_iter()
            .map(|((a, b), gap)| {
                let mut c = Constraint::new(
                    &moves,
                    (rank(a), rank(b)),
                    DVec3::ZERO,
                    (DVec3::ZERO, DVec3::ZERO),
                    gap.normal,
                );
                c.friction = 0.0;
                c.target = -gap.distance;
                c
            })
            .collect();
        iterate(
            gaps.compute(),
            &mut moves,
            &mut constraints,
            Tolerance::Fixed(0.1 * effort.slop * finest),
            passes,
        );
        let ends: Vec<DVec3> = bodies
            .iter()
            .zip(&moves)
            .map(|(&body, moved)| solids[body].end + moved.velocity)
            .collect();
        let fits = |(end, from): (&DVec3, &DVec3)| (*end - *from).length() <= most;
        // Faux aussi pour une valeur non finie.
        if !ends.iter().zip(&from).all(fits) {
            break;
        }
        let active = constraints.iter().filter(|c| c.push > 0.0);
        pushed.extend(active.map(|c| (bodies[c.a], bodies[c.b])));
        for (&body, end) in bodies.iter().zip(ends) {
            if solids[body].inverse_mass > 0.0 {
                solids[body].end = end;
            }
        }
    }
    for (&body, &end) in bodies.iter().zip(&best.1) {
        solids[body].end = end;
    }
    false
}

/// Résolutions d'ensemble au plus de [`straighten`].
const TURNS: usize = 6;
/// Rotation au plus d'un corps par [`straighten`], en radians. Un axe de travers dans la
/// machine à soupapes demande jusqu'à `1e-3` en un tour ; à `1e-3` en tout, un pas sur trois
/// n'y trouvait pas de solution.
const TILT: f64 = 6e-3;
/// Recouvrement relatif au-delà duquel [`straighten`] ne tente rien : ce n'est plus un jeu
/// rattrapé, mais un corps écrasé.
const SHALLOW: f64 = 1e-2;

/// Comme [`project`], en tournant aussi les corps. Un axe de travers dans son trou touche ses
/// deux bords opposés : aucune translation ne l'en sort, une très petite rotation suffit.
///
/// Sans solution, ne change rien.
fn straighten(
    solids: &mut [Solid],
    items: &[Item<'_>],
    pairs: &[(usize, usize)],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    let mut bodies: Vec<usize> = pairs
        .iter()
        .flat_map(|&(first, second)| [items[first].body, items[second].body])
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let rank = |body: usize| bodies.binary_search(&body).unwrap_or_default();
    let from: Vec<(DVec3, DQuat)> = (bodies.iter())
        .map(|&body| (solids[body].end, solids[body].orientation))
        .collect();
    let first_pushed = pushed.len();
    let mut last = f64::INFINITY;
    let mut done = false;
    for round in 0..=TURNS {
        // Les boîtes des pièces sont celles de l'orientation de départ.
        let near = |&(first, second): &(usize, usize)| {
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                let reach = 2.0 * TILT * (item.size.min(1.0) + item.offset.length());
                item.bounds.swept(end, end, reach)
            };
            place(&items[first]).overlaps(&place(&items[second]))
        };
        let close: Vec<(usize, usize)> = pairs.iter().copied().filter(near).collect();
        let on = |&(first, second): &(usize, usize)| {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (&solids[p.body], &solids[q.body]);
            (p.at(a.end, a.orientation), q.at(b.end, b.orientation))
        };
        gaps.prepare(close.iter().map(on));
        let mut worst = 0.0_f64;
        let mut finest = f64::INFINITY;
        let mut found = Vec::new();
        for pair in &close {
            let (on_a, on_b) = on(pair);
            let Some(gap) = gaps.gap(on_a, on_b) else {
                continue;
            };
            let (p, q) = (items[pair.0], items[pair.1]);
            let scale = geometry::scale(p.size, q.size);
            finest = finest.min(scale);
            if gap.distance < -effort.slop * scale {
                worst = worst.max(-gap.distance / scale);
            }
            // Tous les points d'une face : un seul la ferait basculer.
            if let Some(touch) = manifold(gap, on_a, on_b, 2.0 * SHALLOW * scale) {
                found.push(((p.body, q.body), touch));
            }
        }
        done = worst == 0.0;
        if done || round == TURNS || worst > SHALLOW || worst > 0.5 * last {
            break;
        }
        last = worst;
        let mut moves: Vec<Solid> = (bodies.iter())
            .map(|&body| {
                let solid = solids[body].clone();
                Solid {
                    velocity: DVec3::ZERO,
                    angular: DVec3::ZERO,
                    inverse_inertia: if solid.inverse_mass > 0.0 {
                        solid.inverse_inertia
                    } else {
                        DMat3::ZERO
                    },
                    ..solid
                }
            })
            .collect();
        let mut constraints = Vec::new();
        for ((a, b), touch) in found {
            for point in touch.points {
                let mut c = Constraint::new(
                    &moves,
                    (rank(a), rank(b)),
                    point.position,
                    (solids[a].end, solids[b].end),
                    touch.normal,
                );
                c.friction = 0.0;
                c.target = -point.gap;
                constraints.push(c);
            }
        }
        iterate(
            gaps.compute(),
            &mut moves,
            &mut constraints,
            Tolerance::Fixed(0.1 * effort.slop * finest),
            PROJECTION_PASSES,
        );
        let fits = |moved: &Solid| {
            moved.velocity.length() <= PROJECTION_REACH * SHALLOW * finest.min(1.0)
                && moved.angular.length() <= TILT / TURNS as f64
        };
        // Faux aussi pour une valeur non finie.
        if !moves.iter().all(fits) {
            break;
        }
        let active = constraints.iter().filter(|c| c.push > 0.0);
        pushed.extend(active.map(|c| (bodies[c.a], bodies[c.b])));
        for (&body, moved) in bodies.iter().zip(&moves) {
            if solids[body].inverse_mass > 0.0 {
                solids[body].end += moved.velocity;
                let turn = DQuat::from_scaled_axis(moved.angular);
                solids[body].orientation = (turn * solids[body].orientation).normalize();
            }
        }
    }
    if !done {
        pushed.truncate(first_pushed);
        for (&body, (end, orientation)) in bodies.iter().zip(from) {
            solids[body].end = end;
            solids[body].orientation = orientation;
        }
    }
    done
}

/// Séparation économe : elle passe au repli quand le pire recouvrement n'a
/// pas été divisé par au moins `1 / STALL_RATIO` en `STALL_ROUNDS` tours.
const STALL_ROUNDS: usize = 4;
const STALL_RATIO: f64 = 0.5;

/// Passages au plus de [`shock_separate`]. Sur l'effondrement d'un mur de béton
/// sur un cube de 1 kg (rapport de masses jusqu'à 700), il en a fallu au plus
/// quelques-uns, là où la séparation ordinaire échouait après 60 itérations.
pub(super) const SHOCK_PASSES: usize = 20;

/// Repli de [`separate`] quand ses itérations n'ont pas suffi : **propagation
/// des chocs** (Guendelman, Bridson, Fedkiw 2003, section 8.2), appliquée aux
/// positions. Écarter deux corps en proportion de l'inverse de leur masse fait
/// osciller un corps léger coincé entre le sol et un corps lourd : il recule
/// presque seul vers le sol, qui le renvoie. Ici le corps **du dessous** (celui
/// que la correction pousserait dans le sens des forces extérieures) est tenu
/// fixe et l'autre est écarté entièrement ; les paires sont traitées du bas vers
/// le haut. Sans direction de force nette, la correction reste partagée selon
/// les masses.
pub(super) fn shock_separate(
    solids: &mut [Solid],
    pulls: &[DVec3],
    items: &[Item<'_>],
    pairs: &[(usize, usize)],
    effort: Effort,
    gaps: &mut Gaps,
    pushed: &mut Vec<(usize, usize)>,
) -> bool {
    // Hauteur d'une paire : celle de son corps mobile le plus bas, comptée
    // contre la direction des forces.
    let height = |k: usize| {
        let (a, b) = (items[pairs[k].0].body, items[pairs[k].1].body);
        [a, b]
            .into_iter()
            .filter(|&body| solids[body].inverse_mass > 0.0)
            .map(|body| -pulls[body].dot(solids[body].end))
            .fold(f64::INFINITY, f64::min)
    };
    let mut order: Vec<usize> = (0..pairs.len()).collect();
    order.sort_by(|&x, &y| height(x).total_cmp(&height(y)).then(x.cmp(&y)));
    for _ in 0..SHOCK_PASSES {
        let mut clear = true;
        for &k in &order {
            let (p, q) = (items[pairs[k].0], items[pairs[k].1]);
            let (a, b) = (p.body, q.body);
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, 0.0)
            };
            if !place(&p).overlaps(&place(&q)) {
                continue;
            }
            let Some(gap) = gaps.gap(
                p.at(solids[a].end, solids[a].orientation),
                q.at(solids[b].end, solids[b].orientation),
            ) else {
                continue;
            };
            if gap.distance >= -effort.slop * geometry::scale(p.size, q.size) {
                continue;
            }
            clear = false;
            let (mut wa, mut wb) = (solids[a].inverse_mass, solids[b].inverse_mass);
            let down_a = gap.normal.dot(pulls[a]) > 0.5;
            let down_b = (-gap.normal).dot(pulls[b]) > 0.5;
            if down_a && !down_b && wb > 0.0 {
                wa = 0.0;
            } else if down_b && !down_a && wa > 0.0 {
                wb = 0.0;
            }
            let correction = gap.normal * (-gap.distance / (wa + wb));
            pushed.push((a, b));
            solids[a].end += correction * wa;
            solids[b].end -= correction * wb;
        }
        if clear {
            return true;
        }
    }
    // Pas de solution (un débris écrasé entre deux corps qu'il ne peut pas
    // pousser) : le sol a le dernier mot, rien ne finit dessous.
    for &(first, second) in pairs {
        for (of, plane) in [(first, second), (second, first)] {
            let (p, q) = (items[of], items[plane]);
            if q.shape.plane_normal().is_none() || solids[p.body].inverse_mass == 0.0 {
                continue;
            }
            let (a, b) = (&solids[p.body], &solids[q.body]);
            let (on_a, on_b) = (p.at(a.end, a.orientation), q.at(b.end, b.orientation));
            if let Some(gap) = gaps.gap(on_a, on_b)
                && gap.distance < 0.0
            {
                pushed.push((p.body, q.body));
                solids[p.body].end -= gap.normal * gap.distance;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Cuboid, Plane};

    /// Cube (ou sol, `None`) immobile et sans rotation.
    fn solid(id: usize, half: Option<f64>, at: DVec3, inverse_mass: f64) -> Solid {
        let shape: Arc<dyn Shape> = match half {
            Some(half) => Arc::new(Cuboid::new(DVec3::splat(half)).unwrap()),
            None => Arc::new(Plane::new(DVec3::Z).unwrap()),
        };
        Solid {
            id,
            start: at,
            end: at,
            previous: DVec3::ZERO,
            velocity: DVec3::ZERO,
            orientation: DQuat::IDENTITY,
            previous_angular: DVec3::ZERO,
            angular: DVec3::ZERO,
            inverse_mass,
            inverse_inertia: DMat3::ZERO,
            collider: Collider::new(shape, 0.0).unwrap(),
            turned: None,
        }
    }

    /// Un éclat de 1 kg coincé **de côté** entre deux blocs de 1 et 2 t, posés au
    /// sol : la séparation économe et ses tours ordinaires n'y suffisent pas.
    #[test]
    fn a_chip_wedged_sideways_between_heavy_blocks_is_freed() {
        let mut solids = [
            solid(0, None, DVec3::ZERO, 0.0),
            solid(1, Some(0.5), DVec3::new(-0.54, 0.0, 0.5), 1e-3),
            solid(2, Some(0.05), DVec3::new(0.0, 0.0, 0.05), 1.0),
            solid(3, Some(0.5), DVec3::new(0.54, 0.0, 0.5), 5e-4),
        ];
        let center = |s: &[Solid]| 1e3 * s[1].end + s[2].end + 2e3 * s[3].end;
        let before = center(&solids);
        let effort = Effort {
            separations: 60,
            slop: 1e-5,
            economical: true,
            ..Effort::default()
        };
        let pulls = [DVec3::ZERO, -DVec3::Z, -DVec3::Z, -DVec3::Z];
        assert!(separate(
            &mut solids,
            &pulls,
            effort,
            &mut Gaps::default(),
            &mut Vec::new()
        ));
        for pair in [(1, 2), (2, 3)] {
            let apart = solids[pair.1].end.x - solids[pair.0].end.x;
            assert!(apart >= 0.55 - 1e-6, "{pair:?} : {apart} m");
        }
        // Le plus petit déplacement : le centre de masse ne bouge pas.
        assert!((center(&solids) - before).x.abs() < 1e-6 * 3e3);
    }

    /// Une barre de travers dans une rainure à peine plus haute touche ses deux bords
    /// opposés : seule une petite rotation l'en sort.
    #[test]
    fn a_crooked_bar_is_straightened_in_its_groove() {
        let (half, play) = (DVec3::new(0.5, 0.1, 0.1), 1e-4);
        let mut solids = [
            solid(0, Some(1.0), DVec3::new(0.0, 0.0, -1.1 - play), 0.0),
            solid(1, None, DVec3::ZERO, 1.0),
            solid(2, Some(1.0), DVec3::new(0.0, 0.0, 1.1 + play), 0.0),
        ];
        solids[1].collider = Collider::new(Arc::new(Cuboid::new(half).unwrap()), 0.0).unwrap();
        solids[1].orientation = DQuat::from_rotation_y(3e-4);
        solids[1].inverse_inertia = DMat3::from_diagonal(DVec3::new(150.0, 11.5, 11.5));
        let free = |turning: bool| {
            let mut solids = solids.clone();
            let effort = Effort {
                turning,
                ..Effort::default()
            };
            let clear = separate(
                &mut solids,
                &[DVec3::ZERO; 3],
                effort,
                &mut Gaps::default(),
                &mut Vec::new(),
            );
            (clear, solids[1].clone())
        };
        assert!(!free(false).0);
        let (clear, bar) = free(true);
        assert!(clear);
        // Hauteur du coin le plus haut : sous le bord de la rainure.
        let axes = DMat3::from_quat(bar.orientation).transpose().z_axis.abs();
        let top = bar.end.z.abs() + axes.dot(half);
        assert!(top <= 0.1 + play + 1e-6, "{top} m");
        assert!(bar.end.length() <= play + 1e-6, "{}", bar.end);
    }

    /// Un montant qui pivote sous une dalle de 5 t s'y enfonce : sa rotation est
    /// annulée, et la dalle n'est pas soulevée. Le même montant, seul sur le sol,
    /// garde sa rotation.
    #[test]
    fn a_post_crushed_while_turning_does_not_lift_the_slab() {
        let turn = DQuat::from_rotation_y(0.2);
        let mut solids = [
            solid(0, None, DVec3::ZERO, 0.0),
            solid(1, Some(0.1), DVec3::new(0.0, 0.0, 0.1), 1.0 / 30.0),
            solid(2, Some(1.0), DVec3::new(0.0, 0.0, 1.2), 1.0 / 5e3),
            solid(3, Some(0.1), DVec3::new(5.0, 0.0, 0.1), 1.0 / 30.0),
        ];
        solids[1].orientation = turn;
        solids[3].orientation = turn;
        let still = Some(DQuat::IDENTITY);
        let starts = [None, still, still, still];
        let mut gaps = Gaps::default();
        assert_eq!(untwist(&mut solids, &starts, &mut gaps), [1]);
        assert_eq!(solids[1].orientation, DQuat::IDENTITY);
        assert_eq!(solids[3].orientation, turn);
        assert!(separate(
            &mut solids,
            &[-DVec3::Z; 4],
            Effort::default(),
            &mut gaps,
            &mut Vec::new()
        ));
        assert!((solids[2].end.z - 1.2).abs() < 1e-8, "{}", solids[2].end);
    }

    /// Pincé entre deux faces fixes presque parallèles, un cube n'a d'issue que
    /// très loin sur le côté : il n'y est pas envoyé.
    #[test]
    fn a_pinched_piece_is_not_thrown_away() {
        let tilt = |angle: f64| DQuat::from_rotation_y(angle);
        let mut solids = [
            solid(0, Some(1.0), DVec3::new(-1.09, 0.0, 0.0), 0.0),
            solid(1, Some(0.1), DVec3::ZERO, 1.0),
            solid(2, Some(1.0), DVec3::new(1.09, 0.0, 0.0), 0.0),
        ];
        solids[0].orientation = tilt(0.01);
        solids[2].orientation = tilt(-0.01);
        let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
        let items = pieces(&solids, &colliders);
        let (effort, mut gaps) = (Effort::default(), Gaps::default());
        project(
            &mut solids,
            &items,
            &[(0, 1), (1, 2)],
            effort,
            &mut gaps,
            &mut Vec::new(),
        );
        // Enfoncé d'environ 1 cm de chaque côté.
        let moved = solids[1].end.length();
        assert!(moved < 0.15, "envoyé à {moved} m");
    }

    /// Écrasé entre le sol et un bloc qu'il ne peut pas pousser, un débris n'a pas
    /// de place : il reste au-dessus du sol.
    #[test]
    fn a_crushed_debris_never_ends_under_the_ground() {
        let mut solids = [
            solid(0, Some(0.05), DVec3::new(0.0, 0.0, 0.0), 1.0),
            solid(1, Some(0.5), DVec3::new(0.0, 0.0, 0.52), 0.0),
            solid(2, None, DVec3::ZERO, 0.0),
        ];
        let pulls = [-DVec3::Z, DVec3::ZERO, DVec3::ZERO];
        let effort = Effort::default();
        assert!(!separate(
            &mut solids,
            &pulls,
            effort,
            &mut Gaps::default(),
            &mut Vec::new()
        ));
        assert!(solids[0].end.z >= 0.05 - 1e-9, "{}", solids[0].end);
    }

    /// Un cube lourd pousse un cube léger bien au-delà de la marge de recherche,
    /// jusque dans un troisième qui n'était pas voisin au départ : aucun
    /// recouvrement ne reste.
    #[test]
    fn a_piece_pushed_into_a_new_neighbour_is_separated_from_it() {
        let cube = |id, x, inverse_mass| solid(id, Some(0.5), DVec3::X * x, inverse_mass);
        // Écart de 0,3 m entre le deuxième et le troisième : hors des marges.
        let mut solids = [cube(0, 0.0, 0.0), cube(1, 0.6, 1.0), cube(2, 1.9, 1.0)];
        let mut gaps = Gaps::default();
        let clear = separate(
            &mut solids,
            &[DVec3::ZERO; 3],
            Effort::default(),
            &mut gaps,
            &mut Vec::new(),
        );
        assert!(clear);
        for pair in solids.windows(2) {
            let distance = pair[1].end.x - pair[0].end.x;
            assert!(distance >= 1.0 - 1e-8, "reste enfoncé : {distance} m");
        }
    }
}
