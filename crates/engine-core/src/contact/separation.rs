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
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let bounds = item.bounds;
            bounds.swept(solid.end, solid.end, 0.1 * bounds.size().min(1.0))
        })
        .collect();
    let pairs = candidates(&items, solids, &boxes);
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
    for &(first, second) in &pairs {
        let (a, b) = (items[first].body, items[second].body);
        if movable(a) && movable(b) {
            let (ra, rb) = (root(&mut parents, a), root(&mut parents, b));
            parents[ra] = rb;
        }
    }
    let mut groups: Vec<Vec<(usize, usize)>> = Vec::new();
    let mut of_root: BTreeMap<usize, usize> = BTreeMap::new();
    for &(first, second) in &pairs {
        let (a, b) = (items[first].body, items[second].body);
        let moving = if movable(a) { a } else { b };
        let head = root(&mut parents, moving);
        let number = *of_root.entry(head).or_insert_with(|| {
            groups.push(Vec::new());
            groups.len() - 1
        });
        groups[number].push((first, second));
    }
    // Nombre de déplacements de chaque corps, partagé : les groupes n'ont aucun
    // corps mobile en commun.
    let mut moves = vec![0_u32; solids.len()];
    let mut clear = true;
    for group in &groups {
        clear &= separate_group(solids, pulls, &items, group, effort, gaps, &mut moves);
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
    moves: &mut [u32],
) -> bool {
    // Nombre de déplacements qu'avaient les deux corps d'une paire quand elle a
    // été trouvée sans recouvrement : tant qu'aucun n'a bougé, la tester de
    // nouveau donnerait la même réponse.
    let mut cleared: Vec<Option<(u32, u32)>> = vec![None; pairs.len()];
    // Pire recouvrement relatif des derniers tours, pour la séparation économe.
    let mut worsts = [f64::INFINITY; STALL_ROUNDS];
    for round in 0..effort.separations {
        gaps.prepare(
            pairs
                .iter()
                .zip(&cleared)
                .filter_map(|(&(first, second), seen)| {
                    let (p, q) = (items[first], items[second]);
                    let (a, b) = (&solids[p.body], &solids[q.body]);
                    let stale = *seen != Some((moves[p.body], moves[q.body]));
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
        for (&(first, second), seen) in pairs.iter().zip(&mut cleared) {
            let (p, q) = (items[first], items[second]);
            let (a, b) = (p.body, q.body);
            if *seen == Some((moves[a], moves[b])) {
                continue;
            }
            // Des boîtes disjointes n'ont pas de recouvrement à écarter.
            let place = |item: &Item<'_>| {
                let end = solids[item.body].end;
                item.bounds.swept(end, end, 0.0)
            };
            if !place(&p).overlaps(&place(&q)) {
                *seen = Some((moves[a], moves[b]));
                continue;
            }
            let Some(gap) = gaps.gap(
                p.at(solids[a].end, solids[a].orientation),
                q.at(solids[b].end, solids[b].orientation),
            ) else {
                continue;
            };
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
                moves[a] += u32::from(to_a != DVec3::ZERO);
                moves[b] += u32::from(to_b != DVec3::ZERO);
            } else {
                *seen = Some((moves[a], moves[b]));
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
