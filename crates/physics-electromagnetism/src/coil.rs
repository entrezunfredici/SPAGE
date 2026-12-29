//! L'inertie du courant : le champ qu'il crée s'oppose à ses changements, dans son circuit et
//! dans ceux d'à côté (Faraday, Neumann).

use std::f64::consts::PI;

use engine_core::DVec3;

use crate::{Branch, ElectricError, Flow, MU_0, solve};

/// Moyenne de `1/r` entre deux points d'un cube de côté 1.
const CUBE: f64 = 1.882_312_6;
/// Morceaux au plus d'une maille, le long d'un côté.
const PIECES: f64 = 8.0;
/// Tours au plus de la résolution : un par boucle indépendante, plus un.
const TURNS: usize = 60;

/// Un bout de conducteur, presque cubique.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bit {
    /// Milieu, dans le monde.
    pub center: DVec3,
    /// Courant fois longueur, en A·m, ou en m pour un ampère.
    pub flow: DVec3,
    /// Côté du cube, en m.
    pub side: f64,
}

/// Coupe en bouts presque cubiques une maille de centre `center` et de côtés `size`, dans un
/// repère où `place` rend un point du monde et `turn` une direction.
pub fn bits(center: DVec3, size: DVec3, mut take: impl FnMut(DVec3, f64, f64)) {
    let least = size.min_element();
    let n = size
        .to_array()
        .map(|s| (s / least).round().clamp(1.0, PIECES));
    let share = 1.0 / (n[0] * n[1] * n[2]);
    let side = (size.element_product() * share).cbrt();
    for i in 0..n[0] as usize {
        for j in 0..n[1] as usize {
            for k in 0..n[2] as usize {
                let at = [(i, n[0]), (j, n[1]), (k, n[2])].map(|(i, n)| (i as f64 + 0.5) / n - 0.5);
                take(center + size * DVec3::from_array(at), side, share);
            }
        }
    }
}

/// Potentiel vecteur `A` (T·m) en `x` de bouts de courant : `µ₀/4π Σ I dl / r`.
pub fn vector_potential(bits: &[Bit], x: DVec3) -> DVec3 {
    let sum: DVec3 = (bits.iter())
        .map(|bit| {
            // Dans le bout lui-même, la moyenne sur un cube.
            let r = bit.center.distance(x).max(bit.side / CUBE);
            bit.flow / r
        })
        .sum();
    MU_0 / (4.0 * PI) * sum
}

/// Champ `H` (A/m) en `x` de bouts de courant (Biot et Savart).
pub fn field_of(bits: &[Bit], x: DVec3) -> DVec3 {
    let sum: DVec3 = (bits.iter())
        .map(|bit| {
            let to = x - bit.center;
            let r = to.length().max(0.62 * bit.side);
            bit.flow.cross(to) / r.powi(3)
        })
        .sum();
    sum / (4.0 * PI)
}

/// Flux (Wb) d'un potentiel vecteur le long d'un chemin parcouru par un ampère.
pub fn linkage(path: &[Bit], potential: impl Fn(DVec3) -> DVec3) -> f64 {
    path.iter()
        .map(|bit| bit.flow.dot(potential(bit.center)))
        .sum()
}

/// Inductances (H) entre les chemins `paths` : `µ₀/4π ∬ dl·dl′ / r`. Symétrique.
pub fn inductances(paths: &[Vec<Bit>]) -> Vec<f64> {
    let n = paths.len();
    let mut found = vec![0.0; n * n];
    for p in 0..n {
        for q in 0..=p {
            let value = linkage(&paths[p], |x| vector_potential(&paths[q], x));
            (found[p * n + q], found[q * n + p]) = (value, value);
        }
    }
    found
}

/// Ce qui retient le courant d'un réseau pendant un pas.
#[derive(Debug, Clone, Copy)]
pub struct Inertia<'a> {
    /// Vrai pour les branches qui sont de la matière, faux pour un simple contact.
    pub inner: &'a [bool],
    /// Inductance (H) entre nœuds : le courant qui entre dans la matière par le nœud `q`, et le
    /// flux le long du chemin du nœud `p` au premier nœud de sa pièce. `nodes × nodes`.
    pub matrix: &'a [f64],
    /// Flux (Wb) du pas d'avant le long du chemin de chaque nœud.
    pub before: &'a [f64],
    /// Durée du pas, en s.
    pub duration: f64,
}

/// Courant (A) qui entre dans la matière par chaque nœud.
pub fn entering(nodes: usize, branches: &[Branch], inner: &[bool], flow: &Flow) -> Vec<f64> {
    let mut found = vec![0.0; nodes];
    for ((branch, current), _) in (branches.iter().zip(&flow.currents))
        .zip(inner)
        .filter(|(_, inner)| **inner)
    {
        found[branch.ends[0]] += current;
        found[branch.ends[1]] -= current;
    }
    found
}

/// Comme [`solve`], le courant ne changeant qu'aussi vite que le permet son flux :
/// `U = R I + ΔΦ/Δt`, avec le flux de la fin du pas (Euler implicite, stable à tout pas).
///
/// Le nombre d'inconnues vraies est celui des boucles : une résolution par sous-espaces de
/// Krylov (GMRES) les trouve en autant de tours.
///
/// Rend aussi, pour chaque nœud, la tension due au flux : ajoutée au potentiel, elle donne ce
/// qui pousse vraiment le courant dans la matière.
pub fn solve_slowly(
    nodes: usize,
    branches: &[Branch],
    fed: &[f64],
    inertia: Inertia<'_>,
) -> Result<(Flow, Vec<f64>), ElectricError> {
    let Inertia {
        inner,
        matrix,
        before,
        duration,
    } = inertia;
    if inner.len() != branches.len()
        || matrix.len() != nodes * nodes
        || before.len() != nodes
        || !(duration > 0.0 && matrix.iter().chain(before).all(|x| x.is_finite()))
    {
        return Err(ElectricError::InvalidInput(
            "inductances finies et pas positif",
        ));
    }
    // Les tensions `lead` de chaque nœud, dans les branches de matière.
    let with = |lead: &[f64], alone: bool| -> Result<Flow, ElectricError> {
        let branches: Vec<Branch> = (branches.iter().zip(inner))
            .map(|(branch, inner)| {
                let [a, b] = branch.ends;
                let own = if alone { 0.0 } else { branch.emf };
                let more = if *inner { lead[a] - lead[b] } else { 0.0 };
                Branch {
                    emf: own + more,
                    ..*branch
                }
            })
            .collect();
        if alone {
            solve(nodes, &branches, &vec![0.0; nodes])
        } else {
            solve(nodes, &branches, fed)
        }
    };
    let slowed = |x: &[f64]| -> Vec<f64> {
        (matrix.chunks(nodes.max(1)))
            .map(|row| -row.iter().zip(x).map(|(m, i)| m * i).sum::<f64>() / duration)
            .collect()
    };
    let old: Vec<f64> = before.iter().map(|flux| flux / duration).collect();
    let mut target = entering(nodes, branches, inner, &with(&old, false)?);
    // Un courant poussé par le mouvement entre aussi dans la matière.
    for (x, sent) in target.iter_mut().zip(fed) {
        *x -= sent;
    }
    let apply = |x: &[f64]| -> Result<Vec<f64>, ElectricError> {
        let answer = entering(nodes, branches, inner, &with(&slowed(x), true)?);
        Ok(x.iter().zip(answer).map(|(x, y)| x - y).collect())
    };
    let found = gmres(apply, &target, 1e-10)?;
    let lead: Vec<f64> = slowed(&found)
        .iter()
        .zip(&old)
        .map(|(a, b)| a + b)
        .collect();
    Ok((with(&lead, false)?, lead))
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Champ (V/m) qui pousse vraiment les charges d'un métal balayé par un aimant : `given`, dû à
/// l'aimant, plus celui des courants eux-mêmes, qui suivent l'aimant : `e = given + v × B(e)`.
///
/// `speeds` : vitesse (m/s) de chaque maille par rapport à l'aimant ; `own` : induction (T) dans
/// chaque maille des courants que donne un champ ; `precision` : erreur relative admise. À faible vitesse, `e = given`. À grande
/// vitesse, les courants chassent le champ : le freinage diminue et l'aimant est repoussé.
pub fn swept(
    given: &[DVec3],
    speeds: &[DVec3],
    precision: f64,
    own: impl Fn(&[DVec3]) -> Result<Vec<DVec3>, ElectricError>,
) -> Result<Vec<DVec3>, ElectricError> {
    if given.len() != speeds.len() {
        return Err(ElectricError::InvalidInput("une vitesse par maille"));
    }
    consistent(given, precision, |fields| {
        let more = own(fields)?;
        Ok(speeds.iter().zip(more).map(|(v, b)| v.cross(b)).collect())
    })
}

/// Champ (V/m, un par maille) qui se compte lui-même : `e = given + own(e)`, `own` étant linéaire,
/// à `precision` près. Pour des courants dont le champ agit sur eux-mêmes.
pub fn consistent(
    given: &[DVec3],
    precision: f64,
    own: impl Fn(&[DVec3]) -> Result<Vec<DVec3>, ElectricError>,
) -> Result<Vec<DVec3>, ElectricError> {
    let flat = |x: &[DVec3]| x.iter().flat_map(|v| v.to_array()).collect::<Vec<f64>>();
    let vectors = |x: &[f64]| x.chunks(3).map(DVec3::from_slice).collect::<Vec<DVec3>>();
    let apply = |x: &[f64]| -> Result<Vec<f64>, ElectricError> {
        let fields = vectors(x);
        let more = own(&fields)?;
        let left: Vec<DVec3> = (fields.iter().zip(more)).map(|(e, own)| *e - own).collect();
        Ok(flat(&left))
    };
    Ok(vectors(&gmres(apply, &flat(given), precision)?))
}

/// Solution de `apply(x) = target` (Saad et Schultz, 1986), sans redémarrage, à `precision` près.
fn gmres(
    apply: impl Fn(&[f64]) -> Result<Vec<f64>, ElectricError>,
    target: &[f64],
    precision: f64,
) -> Result<Vec<f64>, ElectricError> {
    let size = dot(target, target).sqrt();
    if size == 0.0 {
        return Ok(target.to_vec());
    }
    let mut basis = vec![target.iter().map(|x| x / size).collect::<Vec<_>>()];
    // Colonnes de la matrice de Hessenberg, rendue triangulaire par des rotations.
    let mut columns: Vec<Vec<f64>> = Vec::new();
    let mut turns: Vec<[f64; 2]> = Vec::new();
    let mut rest = vec![size];
    for k in 0..TURNS.min(target.len()) {
        let mut next = apply(&basis[k])?;
        let mut column = vec![0.0; k + 1];
        // Deux passages : le second ôte ce que l'arrondi du premier a laissé.
        for _ in 0..2 {
            for (h, old) in column.iter_mut().zip(&basis) {
                let share = dot(&next, old);
                *h += share;
                next.iter_mut().zip(old).for_each(|(x, y)| *x -= share * y);
            }
        }
        let length = dot(&next, &next).sqrt();
        for (i, [c, s]) in turns.iter().enumerate() {
            let [a, b] = [column[i], column[i + 1]];
            (column[i], column[i + 1]) = (c * a + s * b, c * b - s * a);
        }
        let hold = column[k].hypot(length).max(f64::MIN_POSITIVE);
        let [c, s] = [column[k] / hold, length / hold];
        column[k] = hold;
        columns.push(column);
        turns.push([c, s]);
        let last = rest[k];
        rest[k] = c * last;
        rest.push(-s * last);
        if (s * last).abs() < precision * size || length < 1e-14 * hold {
            break;
        }
        basis.push(next.iter().map(|x| x / length).collect());
    }
    let n = columns.len();
    let mut shares = vec![0.0; n];
    for i in (0..n).rev() {
        let known: f64 = (i + 1..n).map(|j| columns[j][i] * shares[j]).sum();
        shares[i] = (rest[i] - known) / columns[i][i];
    }
    let mut found = vec![0.0; target.len()];
    for (share, line) in shares.iter().zip(&basis) {
        found
            .iter_mut()
            .zip(line)
            .for_each(|(x, y)| *x += share * y);
    }
    Ok(found)
}
