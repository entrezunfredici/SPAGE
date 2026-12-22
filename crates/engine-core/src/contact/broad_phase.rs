//! Phase large : pièces des corps, paires candidates, rayons et portées.

use super::*;

/// Pièces simples de tous les corps, à leur orientation actuelle.
pub(super) fn pieces<'a>(solids: &[Solid], colliders: &'a [Collider]) -> Vec<Item<'a>> {
    let mut items = Vec::new();
    for (body, (collider, solid)) in colliders.iter().zip(solids).enumerate() {
        let (shape, turn) = (collider.shape(), solid.orientation);
        flatten(body, DVec3::ZERO, shape, turn, &mut 0, &mut items);
    }
    items
}

/// Paires dont les boîtes se touchent (tri puis balayage sur `x`), triées pour
/// un résultat reproductible.
pub(super) fn candidates(
    items: &[Item<'_>],
    solids: &[Solid],
    boxes: &[Bounds],
) -> Vec<(usize, usize)> {
    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by(|&a, &b| boxes[a].min.x.total_cmp(&boxes[b].min.x));
    let mut pairs = Vec::new();
    for (rank, &first) in order.iter().enumerate() {
        for &second in &order[rank + 1..] {
            if boxes[second].min.x > boxes[first].max.x {
                break;
            }
            let (a, b) = (items[first].body, items[second].body);
            let movable = solids[a].inverse_mass + solids[b].inverse_mass > 0.0;
            if a != b && movable && boxes[first].overlaps(&boxes[second]) {
                pairs.push((first.min(second), first.max(second)));
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// Les deux pièces d'une paire, là où leurs corps commencent le pas.
pub(super) fn at_start<'a>(
    items: &[Item<'a>],
    solids: &[Solid],
    (first, second): (usize, usize),
) -> (Piece<'a>, Piece<'a>) {
    let (p, q) = (items[first], items[second]);
    let (a, b) = (&solids[p.body], &solids[q.body]);
    (p.at(a.start, a.orientation), q.at(b.start, b.orientation))
}

/// Rayon de chacun des `count` corps autour de son centre ; nul pour un plan.
pub(super) fn radii(items: &[Item<'_>], count: usize) -> Vec<f64> {
    let mut radii = vec![0.0_f64; count];
    for item in items {
        let size = item.offset.length() + item.size;
        if size.is_finite() {
            radii[item.body] = radii[item.body].max(size);
        }
    }
    radii
}

/// Plus grande distance d'un point de chaque corps à son centre : borne de la
/// vitesse qu'un point doit à la rotation. Plus grande que [`radii`], qui ne
/// donne que le demi-côté (un coin de cube est à `√3` fois plus loin). La boîte
/// de la pièce dans son repère contient la forme ; une sphère a son rayon.
pub(super) fn reaches(items: &[Item<'_>], count: usize) -> Vec<f64> {
    let mut reaches = vec![0.0_f64; count];
    for item in items {
        let far = item.shape.sphere_radius().unwrap_or_else(|| {
            let local = Bounds::of(item.shape, DQuat::IDENTITY);
            local.min.abs().max(local.max.abs()).length()
        });
        let reach = item.offset.length() + far;
        if reach.is_finite() {
            reaches[item.body] = reaches[item.body].max(reach);
        }
    }
    reaches
}
