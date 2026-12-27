//! Surface du liquide, représentée par la fraction de volume de chaque maille :
//! reconstruction par un plan et transport conservatif (Weymouth et Yue).
//!
//! Tout est en unités de maille : positions et déplacements vont de 0 à 1.

use engine_core::{Compute, DVec3};

use crate::{Grid, surface::HEAVY};

/// Part de maille négligeable : une maille vide, ou pleine, à cela près n'a pas de
/// surface à reconstruire et n'entraîne pas ses voisines. Son liquide est compté.
pub(crate) const NEGLIGIBLE: f64 = 1e-9;

/// Part du cube unité où `normal·x ≤ offset`, pour des composantes positives ou
/// nulles de somme 1.
pub(crate) fn volume_below(normal: [f64; 3], offset: f64) -> f64 {
    let half = offset.min(1.0 - offset);
    if half <= 0.0 {
        return if offset > 0.5 { 1.0 } else { 0.0 };
    }
    let mut m = normal;
    m.sort_by(f64::total_cmp);
    let [m1, m2, m3] = m;
    let m12 = m1 + m2;
    let a = half;
    // Pyramide, moins ce qui dépasse du cube (Scardovelli et Zaleski).
    let corner = |m: f64| m * m * (m - 3.0 * a);
    let volume = if a < m1 {
        a * a * a / (6.0 * m1 * m2 * m3)
    } else if a < m2 {
        a * (a - m1) / (2.0 * m2 * m3) + m1 * m1 / (6.0 * m2 * m3)
    } else if a >= m12 {
        (2.0 * a - m12) / (2.0 * m3)
    } else if a < m3 {
        (a * a * (3.0 * m12 - a) + corner(m1) + corner(m2)) / (6.0 * m1 * m2 * m3)
    } else {
        (a * a * (3.0 - 2.0 * a) + corner(m1) + corner(m2) + corner(m3)) / (6.0 * m1 * m2 * m3)
    };
    if offset > 0.5 { 1.0 - volume } else { volume }
}

/// Plan qui sépare le liquide (`normal·x ≤ offset`) du vide dans une maille.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Plane {
    normal: [f64; 3],
    offset: f64,
}

impl Plane {
    /// Plan de direction `normal` (vers le vide) laissant `fraction` de liquide.
    pub(crate) fn new(normal: [f64; 3], fraction: f64) -> Self {
        let size: f64 = normal.iter().map(|n| n.abs()).sum();
        if size == 0.0 {
            // Goutte ou bulle isolée, sans direction : à plat.
            return Self::new([0.0, 0.0, 1.0], fraction);
        }
        let normal = normal.map(|n| n / size);
        let positive = normal.map(f64::abs);
        // Le volume croît avec le décalage : fausse position (Illinois), où le bord
        // qui ne bouge pas perd la moitié de son poids, jusqu'aux arrondis.
        let (mut low, mut high) = ((0.0, -fraction), (1.0, 1.0 - fraction));
        let (mut found, mut last) = (fraction, 0.0);
        for _ in 0..60 {
            let rise = high.1 - low.1;
            if rise <= 0.0 {
                break;
            }
            found = (low.0 - low.1 * (high.0 - low.0) / rise).clamp(low.0, high.0);
            let gap = volume_below(positive, found) - fraction;
            if gap.abs() < 1e-15 || high.0 - low.0 < 1e-15 {
                break;
            }
            let halved = if gap * last > 0.0 { 0.5 } else { 1.0 };
            if gap < 0.0 {
                (low, high.1) = ((found, gap), halved * high.1);
            } else {
                (high, low.1) = ((found, gap), halved * low.1);
            }
            last = gap;
        }
        // Repère d'origine : une composante négative retourne son axe.
        let flipped: f64 = normal.iter().map(|n| n.min(0.0)).sum();
        Self {
            normal,
            offset: found + flipped,
        }
    }

    /// Centre du morceau de plan contenu dans la maille, et aire de sa projection le
    /// long de l'axe le plus proche de la normale.
    pub(crate) fn piece(&self) -> ([f64; 3], f64) {
        let n = self.normal;
        let axis = (0..3).fold(0, |a, b| if n[b].abs() > n[a].abs() { b } else { a });
        let (b, d) = ((axis + 1) % 3, (axis + 2) % 3);
        let height = |p: [f64; 2]| (self.offset - n[b] * p[0] - n[d] * p[1]) / n[axis];
        // Le carré unité, privé de ce qui sort de la maille par le haut et le bas.
        let mut shape = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        for top in [false, true] {
            let inside = |p| if top { 1.0 - height(p) } else { height(p) };
            let mut kept = Vec::with_capacity(shape.len() + 1);
            for (k, &p) in shape.iter().enumerate() {
                let q = shape[(k + 1) % shape.len()];
                let (here, there) = (inside(p), inside(q));
                if here >= 0.0 {
                    kept.push(p);
                }
                if here * there < 0.0 {
                    let part = here / (here - there);
                    kept.push([p[0] + part * (q[0] - p[0]), p[1] + part * (q[1] - p[1])]);
                }
            }
            shape = kept;
        }
        let (mut area, mut sum) = (0.0, [0.0; 2]);
        for (k, p) in shape.iter().enumerate() {
            let q = shape[(k + 1) % shape.len()];
            let cross = 0.5 * (p[0] * q[1] - q[0] * p[1]);
            area += cross;
            for (sum, (p, q)) in sum.iter_mut().zip(p.iter().zip(q)) {
                *sum += cross * (p + q) / 3.0;
            }
        }
        let middle = if area > 0.0 {
            sum.map(|s| s / area)
        } else {
            [0.5; 2]
        };
        let mut center = [0.0; 3];
        (center[axis], center[b], center[d]) = (height(middle), middle[0], middle[1]);
        (center, area)
    }

    /// Liquide de la tranche `start ≤ x[axis] ≤ start + width`.
    fn volume_in_slab(&self, axis: usize, start: f64, width: f64) -> f64 {
        let mut normal = self.normal;
        let offset = self.offset - normal[axis] * start;
        normal[axis] *= width;
        let size: f64 = normal.iter().map(|n| n.abs()).sum();
        if size < 1e-300 {
            return if offset >= 0.0 { width } else { 0.0 };
        }
        let flipped: f64 = normal.iter().map(|n| n.min(0.0)).sum();
        width * volume_below(normal.map(|n| n.abs() / size), (offset - flipped) / size)
    }
}

/// Direction du vide, en unités de maille : différences centrées de colonnes, ou
/// formule de Youngs quand la surface est trop courbée pour elles.
pub(crate) fn normal(grid: &Grid, fraction: &[f64], i: usize) -> [f64; 3] {
    // Voisinage 3 × 3 × 3. Une paroi reflète la maille qui la touche.
    let at = grid.coordinates(i);
    let around: [[usize; 3]; 3] = std::array::from_fn(|a| {
        let stride = grid.stride(a);
        let (here, last) = (at[a], grid.cells[a] - 1);
        let ends = match grid.is_periodic(a) {
            true => [
                if here == 0 { last } else { here - 1 },
                if here == last { 0 } else { here + 1 },
            ],
            false => [here.saturating_sub(1), (here + 1).min(last)],
        };
        [ends[0], here, ends[1]].map(|k| k * stride)
    });
    let mut c = [[[0.0; 3]; 3]; 3];
    for (x, plane) in c.iter_mut().enumerate() {
        for (y, line) in plane.iter_mut().enumerate() {
            for (z, value) in line.iter_mut().enumerate() {
                *value = fraction[around[0][x] + around[1][y] + around[2][z]];
            }
        }
    }
    // Valeur à la position `i` sur l'axe `a`, `j` sur `b`, au milieu du dernier.
    let get = |a: usize, i: usize, b: usize, j: usize| {
        let mut index = [1; 3];
        (index[a], index[b]) = (i, j);
        c[index[0]][index[1]][index[2]]
    };
    let unit = |n: [f64; 3]| {
        let size: f64 = n.iter().map(|n| n.abs()).sum();
        if size > 0.0 { n.map(|n| n / size) } else { n }
    };
    // Colonnes le long de `axis` : la surface y est une hauteur, de pentes
    // centrées. La bonne colonne est celle dont la normale est la plus alignée.
    let mut best = [0.0; 3];
    let mut alignment = 0.0;
    for axis in 0..3 {
        let end = |k: usize| get(axis, k, (axis + 1) % 3, 1);
        let side = end(0) - end(2);
        if side == 0.0 {
            continue;
        }
        let mut n = [0.0; 3];
        n[axis] = side.signum();
        for b in (0..3).filter(|&b| b != axis) {
            let column = |j: usize| (0..3).map(|k| get(axis, k, b, j)).sum::<f64>();
            n[b] = 0.5 * (column(0) - column(2));
        }
        let n = unit(n);
        if n[axis].abs() > alignment {
            (best, alignment) = (n, n[axis].abs());
        }
    }
    let mut youngs = [0.0; 3];
    for (axis, n) in youngs.iter_mut().enumerate() {
        let (b, d) = ((axis + 1) % 3, (axis + 2) % 3);
        for (j, wj) in [1.0, 2.0, 1.0].into_iter().enumerate() {
            for (k, wk) in [1.0, 2.0, 1.0].into_iter().enumerate() {
                let value = |end: usize| {
                    let mut index = [0; 3];
                    (index[axis], index[b], index[d]) = (end, j, k);
                    c[index[0]][index[1]][index[2]]
                };
                *n += wj * wk * (value(0) - value(2));
            }
        }
    }
    let youngs = unit(youngs);
    let steepest = youngs.iter().fold(0.0, |m: f64, n| m.max(n.abs()));
    if alignment == 0.0 || (steepest > 0.0 && alignment > steepest) {
        youngs
    } else {
        best
    }
}

/// Prolonge le liquide dans les mailles couvertes, dont `outward` donne la normale
/// sortante du corps. La surface y continue à l'horizontale, vers l'intérieur du
/// corps : une eau plate reste plate si `gravity` suit un axe de la grille. Sous
/// ou sur une coque presque horizontale, la maille voisine décide.
pub(crate) fn extend(
    grid: &Grid,
    compute: &Compute,
    fraction: &mut [f64],
    outward: &[Option<DVec3>],
    gravity: DVec3,
) {
    /// Cosinus au-delà duquel la coque est dite horizontale.
    const FLAT: f64 = 0.9;
    let vertical = (0..3)
        .filter(|&a| gravity[a] != 0.0 && !grid.is_invariant(a))
        .max_by(|&a, &b| gravity[a].abs().total_cmp(&gravity[b].abs()));
    let mut known: Vec<bool> = outward.iter().map(Option::is_none).collect();
    let mut hidden: Vec<usize> = (0..known.len()).filter(|&i| !known[i]).collect();
    loop {
        let (values, sources) = (&*fraction, &known);
        let found = compute.map(hidden.len(), |k| {
            let i = hidden[k];
            let mut normal = outward[i]?;
            if let Some(a) = vertical {
                if normal[a].abs() > FLAT {
                    let j = grid
                        .neighbor(i, a, normal[a] > 0.0)
                        .filter(|&j| sources[j])?;
                    return Some(if normal[a] * gravity[a] > 0.0 {
                        // Au-dessus d'une maille pleine, à un copeau de vide près.
                        (10.0 * values[j] - 9.0).max(0.0)
                    } else if values[j] > NEGLIGIBLE {
                        1.0
                    } else {
                        0.0
                    });
                }
                normal[a] = 0.0;
            }
            let (mut sum, mut total) = (0.0, 0.0);
            for k in 0..27 {
                let d = [k % 3, k / 3 % 3, k / 9].map(|d| d as f64 - 1.0);
                let along: f64 = (0..3).map(|a| normal[a] * d[a] * grid.spacing[a]).sum();
                if along <= 0.0 || vertical.is_some_and(|a| d[a] != 0.0) {
                    continue;
                }
                let j = (0..3)
                    .filter(|&a| d[a] != 0.0)
                    .try_fold(i, |j, a| grid.neighbor(j, a, d[a] > 0.0));
                if let Some(j) = j.filter(|&j| sources[j]) {
                    let weight = along * along / d.iter().map(|d| d * d).sum::<f64>();
                    sum += weight * values[j];
                    total += weight;
                }
            }
            (total > 0.0).then(|| (sum / total).clamp(0.0, 1.0))
        });
        let before = hidden.len();
        for (&i, found) in hidden.iter().zip(found) {
            if let Some(value) = found {
                (fraction[i], known[i]) = (value, true);
            }
        }
        hidden.retain(|&i| !known[i]);
        if hidden.len() == before {
            return;
        }
    }
}

/// Déplace le liquide pendant `time_step`. `velocity` est aux faces basses ;
/// `pressurized` désigne les mailles où sa divergence est nulle : le volume total
/// y est alors conservé exactement. `reversed` inverse l'ordre des axes.
///
/// Les fractions restent entre 0 et 1 si le volume qui entre dans chaque maille
/// ne dépasse pas la moitié de la maille depuis le choix de `pressurized`, fait
/// là où la fraction dépassait ½.
///
/// `heat` est l'énergie massique de chaque maille : elle suit le liquide, et son total
/// est conservé.
#[allow(clippy::too_many_arguments)]
pub(crate) fn transport(
    grid: &Grid,
    compute: &Compute,
    fraction: &mut Vec<f64>,
    mut heat: Option<&mut Vec<f64>>,
    velocity: &[Vec<f64>; 3],
    pressurized: &[bool],
    time_step: f64,
    reversed: bool,
) {
    // Énergie qui compense la compression de chaque axe : la même pour les trois, donc
    // sans effet sur le total.
    let resting = heat.as_deref().cloned();
    for pass in 0..3 {
        let axis = if reversed { 2 - pass } else { pass };
        if grid.is_invariant(axis) {
            continue;
        }
        let scale = time_step / grid.spacing[axis];
        let (c, u) = (&*fraction, &velocity[axis]);
        // Volume de liquide qui passe la face basse de chaque maille.
        let flux = compute.map_from(HEAVY, c.len(), |i| {
            let shift = u[i] * scale;
            if shift == 0.0 {
                return 0.0;
            }
            let Some(before) = grid.previous(i, axis, grid.coordinates(i)[axis]) else {
                return 0.0;
            };
            let donor = if shift > 0.0 { before } else { i };
            let (width, content) = (shift.abs(), c[donor]);
            let volume = if content.min(1.0 - content) < NEGLIGIBLE {
                content * width
            } else {
                let start = if shift > 0.0 { 1.0 - width } else { 0.0 };
                Plane::new(normal(grid, c, donor), content).volume_in_slab(axis, start, width)
            };
            // Ni plus que le liquide présent, ni moins que ce que le vide présent
            // peut remplacer.
            volume
                .max(content + width - 1.0)
                .min(content.min(width))
                .max(0.0)
                .copysign(shift)
        });
        let moved = compute.map(c.len(), |i| {
            let next = grid.next(i, axis, grid.coordinates(i)[axis]);
            let at_next = |values: &[f64]| next.map_or(0.0, |j| values[j]);
            let mut value = c[i] - (at_next(&flux) - flux[i]);
            if pressurized[i] {
                // Compression due au seul axe courant, compensée par les autres.
                value += (at_next(u) - u[i]) * scale;
            }
            value
        });
        if let (Some(heat), Some(resting)) = (heat.as_deref_mut(), &resting) {
            let h = &*heat;
            // Énergie portée par ce volume : celle du donneur, suivie selon sa pente.
            let carried = compute.map(c.len(), |i| {
                if flux[i] == 0.0 {
                    return 0.0;
                }
                let forward = flux[i] > 0.0;
                let donor = grid
                    .neighbor(i, axis, false)
                    .filter(|_| forward)
                    .unwrap_or(i);
                let beside = |ahead: bool| {
                    (grid.neighbor(donor, axis, ahead)).filter(|&j| c[j] > 0.5 && c[donor] > 0.5)
                };
                let slope = match (beside(false), beside(true)) {
                    (Some(low), Some(high)) => limited(h[donor] - h[low], h[high] - h[donor]),
                    _ => 0.0,
                };
                let ahead = 0.5 * (1.0 - (u[i] * scale).abs());
                flux[i] * (h[donor] + if forward { ahead } else { -ahead } * slope)
            });
            *heat = compute.map(c.len(), |i| {
                if moved[i] < NEGLIGIBLE {
                    return h[i];
                }
                let next = grid.next(i, axis, grid.coordinates(i)[axis]);
                let at_next = |values: &[f64]| next.map_or(0.0, |j| values[j]);
                let mut content = c[i] * h[i] - (at_next(&carried) - carried[i]);
                if pressurized[i] {
                    content += resting[i] * (at_next(u) - u[i]) * scale;
                }
                let value = content / moved[i];
                if moved[i] > 0.01 {
                    return value;
                }
                // Un filet : le quotient de deux restes, à garder entre ses voisins.
                let around =
                    [false, true].map(|f| grid.neighbor(i, axis, f).map_or(h[i], |j| h[j]));
                let low = h[i].min(around[0]).min(around[1]);
                let high = h[i].max(around[0]).max(around[1]);
                value.clamp(low, high)
            });
        }
        *fraction = moved;
    }
}

/// Pente entre deux différences voisines, nulle à un extremum (limiteur MC).
fn limited(back: f64, front: f64) -> f64 {
    if back * front <= 0.0 {
        return 0.0;
    }
    (2.0 * back.abs().min(front.abs()))
        .min(0.5 * (back + front).abs())
        .copysign(back)
}

/// Parts mouillées des faces de la maille `i` : pour chaque axe, basse puis haute.
pub(crate) fn wetted_faces(grid: &Grid, fraction: &[f64], i: usize) -> [[f64; 2]; 3] {
    /// Tranche où la mesurer, en part de maille.
    const THIN: f64 = 1e-3;
    let content = fraction[i];
    if content.min(1.0 - content) < NEGLIGIBLE {
        return [[content.round(); 2]; 3];
    }
    let plane = Plane::new(normal(grid, fraction, i), content);
    std::array::from_fn(|axis| {
        [0.0, 1.0 - THIN].map(|start| plane.volume_in_slab(axis, start, THIN) / THIN)
    })
}

/// Distance du centre de la maille `i`, sous pression, à la surface en allant
/// vers sa voisine vide `j`, en mailles.
pub(crate) fn surface_distance(
    grid: &Grid,
    fraction: &[f64],
    [i, j]: [usize; 2],
    axis: usize,
    forward: bool,
) -> f64 {
    /// Évite une division par zéro quand la surface touche le centre.
    const CLOSEST: f64 = 1e-9;
    let (behind, beyond) = (
        grid.neighbor(i, axis, !forward),
        grid.neighbor(j, axis, forward),
    );
    let (back, front) = (
        behind.map_or(1.0, |k| fraction[k]),
        beyond.map_or(0.0, |k| fraction[k]),
    );
    // Hauteur de la colonne quand elle va du plein au vide ; exacte pour un plan.
    let height = back + fraction[i] + fraction[j] + front - 1.5;
    let distance = if back > 1.0 - NEGLIGIBLE && front < NEGLIGIBLE {
        height
    } else {
        (fraction[i] - 0.5) / (fraction[i] - fraction[j])
    };
    distance.clamp(CLOSEST, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Boundary;

    /// Suite déterministe de nombres de ]0 ; 1[.
    fn sequence() -> impl FnMut() -> f64 {
        let mut n = 0u32;
        move || {
            n += 1;
            (f64::from(n) * 0.618_033_988_749_894_9).fract()
        }
    }

    #[test]
    fn the_volume_under_a_plane_matches_a_fine_sampling() {
        const N: usize = 60;
        let mut next = sequence();
        for case in 0..60 {
            let mut n = [next(), next(), next()];
            // Aussi des plans parallèles à un ou deux axes, et presque.
            for (axis, n) in n.iter_mut().enumerate() {
                if case % 4 == axis {
                    *n *= [0.0, 1e-7][case % 2];
                }
            }
            let size: f64 = n.iter().sum();
            let n = n.map(|n| n / size);
            let offset = next();
            let at = |k: usize| (k as f64 + 0.5) / N as f64;
            let mut sampled = 0.0;
            for x in 0..N {
                for y in 0..N {
                    // Exact le long de z, échantillonné sur x et y.
                    let rest = offset - n[0] * at(x) - n[1] * at(y);
                    sampled += if n[2] > 1e-3 {
                        (rest / n[2]).clamp(0.0, 1.0)
                    } else {
                        f64::from(u8::from(rest - 0.5 * n[2] > 0.0))
                    };
                }
            }
            sampled /= (N * N) as f64;
            let volume = volume_below(n, offset);
            assert!((volume - sampled).abs() < 0.02, "{n:?} {offset}");
        }
    }

    #[test]
    fn a_plane_contains_the_requested_volume_and_its_slabs_add_up() {
        let mut next = sequence();
        for _ in 0..2000 {
            let n = [next() - 0.5, next() - 0.5, next() - 0.5];
            let (fraction, cut) = (next(), next());
            let plane = Plane::new(n, fraction);
            for axis in 0..3 {
                assert!((plane.volume_in_slab(axis, 0.0, 1.0) - fraction).abs() < 1e-12);
                let parts = plane.volume_in_slab(axis, 0.0, cut)
                    + plane.volume_in_slab(axis, cut, 1.0 - cut);
                assert!((parts - fraction).abs() < 1e-12);
            }
        }
    }

    /// Disque qui tourne en bloc d'un tour : il doit revenir sur lui-même.
    fn rotation_error(cells: usize) -> f64 {
        let h = 1.0 / cells as f64;
        let grid = Grid::new(
            [cells, cells, 1],
            [h, h, 1.0],
            [Boundary::STILL, Boundary::STILL, Boundary::Periodic],
        )
        .unwrap();
        let start = grid.fractions(|x| 0.15 - f64::hypot(x.x - 0.5, x.y - 0.7));
        let mut velocity: [Vec<f64>; 3] = std::array::from_fn(|_| vec![0.0; grid.len()]);
        for i in 0..grid.len() {
            velocity[0][i] = 0.5 - grid.face_center(0, i).y;
            velocity[1][i] = grid.face_center(1, i).x - 0.5;
        }
        for i in 0..grid.len() {
            for (axis, u) in velocity.iter_mut().enumerate().take(2) {
                if grid.is_wall_face(axis, grid.coordinates(i)[axis]) {
                    u[i] = 0.0;
                }
            }
        }
        let steps = cells * 14;
        let dt = std::f64::consts::TAU / steps as f64;
        let mut c = start.clone();
        for step in 0..steps {
            let full: Vec<bool> = c.iter().map(|c| *c > 0.5).collect();
            let reversed = step % 2 == 1;
            transport(
                &grid,
                &Compute::serial(),
                &mut c,
                None,
                &velocity,
                &full,
                dt,
                reversed,
            );
            assert!(c.iter().all(|c| (-1e-12..=1.0 + 1e-12).contains(c)));
        }
        let (before, after): (f64, f64) = (start.iter().sum(), c.iter().sum());
        assert!((after / before - 1.0).abs() < 1e-11, "volume");
        h * h
            * start
                .iter()
                .zip(&c)
                .map(|(a, b)| (a - b).abs())
                .sum::<f64>()
    }

    #[test]
    fn a_rotating_disc_keeps_its_volume_and_converges_to_itself() {
        let errors = [32, 64].map(rotation_error);
        println!("disque en rotation, aire déplacée : {errors:?}");
        assert!(errors[1] < 0.01 * std::f64::consts::PI * 0.15 * 0.15);
        assert!(errors[0] / errors[1] > 2.5, "{errors:?}");
    }
}
