//! Courbure de la surface, pour la tension de surface : hauteurs de colonnes, ou à
//! défaut paraboloïde ajusté aux morceaux de surface voisins (Aniszewski et al.,
//! 2021, équations 50 à 52 et annexe A). Voir
//! `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use engine_core::{Compute, DVec3};

use crate::{
    Grid,
    interface::{Plane, normal},
};

/// Une maille vide ou pleine à cela près termine une colonne : le transport laisse
/// des traces derrière la surface.
const TRACE: f64 = 1e-4;

/// Mailles explorées de chaque côté : assez pour une pente de deux.
const REACH: usize = 4;

/// Portée de l'ajustement, en mailles.
const FARTHEST: f64 = 2.5;

/// Courbure (1/m, positive pour une goutte) dans les mailles qui bordent la
/// surface ; `None` ailleurs, et là où une goutte est trop petite pour la grille.
pub(crate) fn curvature(
    grid: &Grid,
    compute: &Compute,
    fraction: &[f64],
    pressurized: &[bool],
) -> Vec<Option<f64>> {
    let n = grid.len();
    let around = |i: usize| {
        (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .flat_map(move |a| [false, true].map(|forward| grid.neighbor(i, a, forward)))
            .flatten()
    };
    let near: Vec<bool> = compute.map(n, |i| around(i).any(|j| pressurized[i] != pressurized[j]));
    let direct = compute.map(n, |i| {
        near[i]
            .then(|| by_heights(grid, fraction, i).or_else(|| by_fit(grid, fraction, i)))
            .flatten()
    });
    // Trop peu de surface autour : moyenne des mailles voisines qui en ont.
    let mut found = direct;
    for _ in 0..2 {
        let known = &found;
        found = compute.map(n, |i| {
            if !near[i] || known[i].is_some() {
                return known[i];
            }
            let (mut sum, mut count) = (0.0, 0.0);
            for k in 0..27 {
                let steps = [k % 3, k / 3 % 3, k / 9];
                let j = (0..3)
                    .filter(|&a| steps[a] != 1)
                    .try_fold(i, |j, a| grid.neighbor(j, a, steps[a] == 2));
                if let Some(value) = j.filter(|&j| j != i).and_then(|j| known[j]) {
                    (sum, count) = (sum + value, count + 1.0);
                }
            }
            (count > 0.0).then(|| sum / count)
        });
    }
    found
}

/// Courbure de la surface vue comme une hauteur le long de l'axe le plus proche de
/// sa normale, ou à défaut du suivant.
fn by_heights(grid: &Grid, fraction: &[f64], i: usize) -> Option<f64> {
    let normal = normal(grid, fraction, i);
    let mut axes = [0, 1, 2];
    axes.sort_by(|&a, &b| normal[b].abs().total_cmp(&normal[a].abs()));
    axes.into_iter()
        .filter(|&a| normal[a] != 0.0 && !grid.is_invariant(a))
        .find_map(|axis| along(grid, fraction, i, axis, normal[axis] > 0.0))
}

/// Courbure du paraboloïde le plus proche des morceaux de surface voisins, chacun
/// compté selon son aire et sa distance. Une moyenne de courbures voisines ne verrait
/// pas la surface se creuser ici, et rien ne la ramènerait ; un voisinage de trois
/// mailles laisse aussi grandir des bosses dans les diagonales.
fn by_fit(grid: &Grid, fraction: &[f64], i: usize) -> Option<f64> {
    let size = DVec3::from_array(grid.spacing);
    let flat = (0..3).find(|&a| grid.is_invariant(a));
    let up = (DVec3::from_array(normal(grid, fraction, i)) / size).try_normalize()?;
    let side = match flat {
        Some(a) => DVec3::from_array(std::array::from_fn(|b| f64::from(u8::from(a == b)))),
        None => up.any_orthonormal_vector(),
    };
    let across = up.cross(side);
    // Dans le plan : z = a x² + b x + c ; sinon, s'ajoutent y², x y et y.
    let terms = if flat.is_some() { 3 } else { 6 };
    let mut system = [[0.0; 7]; 6];
    let mut count = 0;
    let mut add = |from: DVec3, weight: f64| {
        let point = from * size;
        let (x, y, z) = (point.dot(across), point.dot(side), point.dot(up));
        let row = [x * x, x, 1.0, y * y, x * y, y];
        for (p, line) in system.iter_mut().enumerate().take(terms) {
            for q in 0..terms {
                line[q] += weight * row[p] * row[q];
            }
            line[6] += weight * row[p] * z;
        }
        count += 1;
    };
    let widest = size.max_element();
    let reach = FARTHEST * widest;
    for k in 0..125_i32 {
        let steps = [k % 5, k / 5 % 5, k / 25].map(|s| s - 2);
        if flat.is_some_and(|a| steps[a] != 0) {
            continue;
        }
        let j = (0..3).try_fold(i, |j, a| {
            (0..steps[a].abs()).try_fold(j, |j, _| grid.neighbor(j, a, steps[a] > 0))
        });
        let Some(j) = j.filter(|&j| fraction[j] > TRACE && fraction[j] < 1.0 - TRACE) else {
            continue;
        };
        let (center, area) = Plane::new(normal(grid, fraction, j), fraction[j]).piece();
        let from = DVec3::from_array(steps.map(f64::from)) + DVec3::from_array(center) - 0.5;
        let near = 1.0 - ((from * size).length() / reach).powi(2);
        if near > 0.0 {
            add(from, area * near * near);
        }
    }
    if count < terms {
        return None;
    }
    let [a, slope, _, b, twist, tilt] = solve(system, terms)?;
    let (fxx, fyy) = (2.0 * a, 2.0 * b);
    let bend = fxx * (1.0 + tilt * tilt) + fyy * (1.0 + slope * slope) - 2.0 * twist * slope * tilt;
    let found = -bend / (1.0 + slope * slope + tilt * tilt).powf(1.5);
    // Une surface plus courbée que la grille ne peut la voir : ajustement sans valeur.
    let most = 2.0 / size.min_element();
    Some(found.clamp(-most, most))
}

/// Résout un petit système linéaire, second membre en dernière colonne ; `None` s'il
/// est singulier.
fn solve(mut m: [[f64; 7]; 6], n: usize) -> Option<[f64; 6]> {
    for k in 0..n {
        let largest = |a: &usize, b: &usize| m[*a][k].abs().total_cmp(&m[*b][k].abs());
        let pivot = (k..n).max_by(largest)?;
        let scale: f64 = (0..n).map(|q| m[pivot][q].abs()).sum();
        if m[pivot][k].abs() <= 1e-10 * scale || scale == 0.0 {
            return None;
        }
        m.swap(k, pivot);
        for row in 0..n {
            if row != k {
                let factor = m[row][k] / m[k][k];
                for q in 0..7 {
                    m[row][q] -= factor * m[k][q];
                }
            }
        }
    }
    let mut x = [0.0; 6];
    for (k, x) in x.iter_mut().enumerate().take(n) {
        *x = m[k][6] / m[k][k];
    }
    Some(x)
}

fn along(grid: &Grid, fraction: &[f64], i: usize, axis: usize, up: bool) -> Option<f64> {
    let sides = [(axis + 1) % 3, (axis + 2) % 3];
    let h = sides.map(|b| grid.spacing[b]);
    let mut heights = [[0.0; 3]; 3];
    for (p, line) in heights.iter_mut().enumerate() {
        for (q, value) in line.iter_mut().enumerate() {
            // Une paroi reflète la colonne qui la touche : angle de contact droit.
            let j = [(sides[0], p), (sides[1], q)]
                .into_iter()
                .filter(|(_, step)| *step != 1)
                .fold(i, |j, (b, step)| {
                    grid.neighbor(j, b, step == 2).unwrap_or(j)
                });
            *value = height(grid, fraction, j, axis, up)? * grid.spacing[axis];
        }
    }
    let z = heights;
    let (fx, fy) = (
        (z[2][1] - z[0][1]) / (2.0 * h[0]),
        (z[1][2] - z[1][0]) / (2.0 * h[1]),
    );
    let fxx = (z[2][1] - 2.0 * z[1][1] + z[0][1]) / (h[0] * h[0]);
    let fyy = (z[1][2] - 2.0 * z[1][1] + z[1][0]) / (h[1] * h[1]);
    let fxy = (z[2][2] - z[0][2] - z[2][0] + z[0][0]) / (4.0 * h[0] * h[1]);
    let bend = fxx * (1.0 + fy * fy) + fyy * (1.0 + fx * fx) - 2.0 * fxy * fx * fy;
    Some(-bend / (1.0 + fx * fx + fy * fy).powf(1.5))
}

/// Hauteur du liquide dans la colonne de la maille `i`, comptée du centre de cette
/// maille vers le vide (`up` : grandes coordonnées), en mailles ; `None` si la
/// colonne ne va pas d'une maille pleine à une maille vide.
fn height(grid: &Grid, fraction: &[f64], i: usize, axis: usize, up: bool) -> Option<f64> {
    let is_full = |c: f64| c > 1.0 - TRACE;
    let is_empty = |c: f64| c < TRACE;
    let mut sum = fraction[i] - 0.5;
    let (mut j, mut c) = (i, fraction[i]);
    let mut steps = 0;
    while !is_full(c) {
        steps += 1;
        if steps > REACH {
            return None;
        }
        // Le liquide s'appuie sur la paroi.
        let Some(next) = grid.neighbor(j, axis, !up) else {
            break;
        };
        (j, c) = (next, fraction[next]);
        sum += c - 1.0;
    }
    (j, c) = (i, fraction[i]);
    steps = 0;
    while !is_empty(c) {
        steps += 1;
        if steps > REACH {
            return None;
        }
        let Some(next) = grid.neighbor(j, axis, up) else {
            break;
        };
        (j, c) = (next, fraction[next]);
        sum += c;
    }
    Some(sum)
}

#[cfg(test)]
mod tests {
    use engine_core::DVec3;

    use super::*;
    use crate::Boundary;

    /// Plus grand écart relatif à la courbure d'une boule de `size` mailles de
    /// rayon, pour plusieurs centres.
    fn worst(size: f64, flat: bool) -> f64 {
        let cells = (2.0 * size) as usize + 5;
        let depth = if flat { 1 } else { cells };
        let grid = Grid::new([cells, cells, depth], [1.0; 3], [Boundary::Periodic; 3]).unwrap();
        let exact = if flat { 1.0 } else { 2.0 } / size;
        let mut worst = 0.0f64;
        for shift in 0..5 {
            let s = f64::from(shift);
            let middle = DVec3::splat(0.5 * cells as f64);
            let center = middle + 0.2 * DVec3::new(s, 1.7 * s % 5.0, 2.3 * s % 5.0) - 0.5;
            let level = |x: DVec3| {
                let from = x - center;
                size - if flat {
                    from.truncate().length()
                } else {
                    from.length()
                }
            };
            let fraction = grid.fractions(level);
            let full: Vec<bool> = fraction.iter().map(|c| *c > 0.5).collect();
            let found = curvature(&grid, &Compute::new(), &fraction, &full);
            for i in 0..grid.len() {
                for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
                    if grid
                        .neighbor(i, a, true)
                        .is_some_and(|j| full[i] != full[j])
                    {
                        let error = found[i].map_or(1.0, |k| (k / exact - 1.0).abs());
                        worst = worst.max(error);
                    }
                }
            }
        }
        worst
    }

    #[test]
    fn heights_give_the_curvature_of_circles_and_balls() {
        for flat in [true, false] {
            let errors = [4.0, 8.0, 16.0].map(|size| worst(size, flat));
            println!("courbure, plan : {flat}, écarts maximaux : {errors:?}");
            assert!(errors[1] < 0.03 && errors[2] < 0.03, "{errors:?}");
        }
    }
}
