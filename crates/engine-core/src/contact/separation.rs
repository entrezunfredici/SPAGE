//! Écartement des recouvrements restants en fin de pas.

use super::*;

/// Écarte les recouvrements restants en **translation** seule, sans changer les
/// vitesses. Tourner un corps ici changerait son énergie de rotation. Retourne
/// `false` s'il en reste.
///
/// `pulls` donne, pour chaque corps, la direction des forces extérieures du pas
/// (unitaire, nulle sans force) : elle sert au repli de [`shock_separate`].
pub(crate) fn separate(
    solids: &mut [Solid],
    pulls: &[DVec3],
    effort: Effort,
    gaps: &mut Gaps,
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
        clear = separate_pairs(solids, pulls, &items, &pairs, effort, gaps);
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
        clear &= separate_group(solids, pulls, items, group, effort, gaps);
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
    shock_separate(solids, pulls, items, pairs, effort, gaps)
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
            solids[a].end += correction * wa;
            solids[b].end -= correction * wb;
        }
        if clear {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Cuboid;

    /// Un cube lourd pousse un cube léger bien au-delà de la marge de recherche,
    /// jusque dans un troisième qui n'était pas voisin au départ : aucun
    /// recouvrement ne reste.
    #[test]
    fn a_piece_pushed_into_a_new_neighbour_is_separated_from_it() {
        let shape = Arc::new(Cuboid::new(DVec3::splat(0.5)).unwrap());
        let collider = Collider::new(shape, 0.0).unwrap();
        let solid = |id: usize, x: f64, inverse_mass: f64| Solid {
            id,
            start: DVec3::X * x,
            end: DVec3::X * x,
            previous: DVec3::ZERO,
            velocity: DVec3::ZERO,
            orientation: DQuat::IDENTITY,
            previous_angular: DVec3::ZERO,
            angular: DVec3::ZERO,
            inverse_mass,
            inverse_inertia: DMat3::ZERO,
            collider: collider.clone(),
            turned: None,
        };
        // Écart de 0,3 m entre le deuxième et le troisième : hors des marges.
        let mut solids = [solid(0, 0.0, 0.0), solid(1, 0.6, 1.0), solid(2, 1.9, 1.0)];
        let mut gaps = Gaps::default();
        let clear = separate(&mut solids, &[DVec3::ZERO; 3], Effort::default(), &mut gaps);
        assert!(clear);
        for pair in solids.windows(2) {
            let distance = pair[1].end.x - pair[0].end.x;
            assert!(distance >= 1.0 - 1e-8, "reste enfoncé : {distance} m");
        }
    }
}
