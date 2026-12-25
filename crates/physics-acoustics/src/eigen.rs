//! Valeurs propres d'un problème symétrique généralisé `K a = λ M a`, matrices pleines.

/// Matrice carrée pleine, ligne par ligne.
#[derive(Clone)]
pub(crate) struct Matrix {
    pub n: usize,
    pub data: Vec<f64>,
}

impl Matrix {
    pub fn zeros(n: usize) -> Self {
        Self {
            n,
            data: vec![0.0; n * n],
        }
    }

    pub fn row(&self, i: usize) -> &[f64] {
        &self.data[i * self.n..(i + 1) * self.n]
    }

    fn at(&self, i: usize, j: usize) -> f64 {
        self.data[i * self.n + j]
    }

    pub fn set(&mut self, i: usize, j: usize, value: f64) {
        self.data[i * self.n + j] = value;
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Facteur de Cholesky, triangulaire inférieur ; `None` si `m` n'est pas définie
/// positive.
fn cholesky(m: &Matrix) -> Option<Matrix> {
    let n = m.n;
    let mut l = Matrix::zeros(n);
    for i in 0..n {
        for j in 0..=i {
            let rest = m.at(i, j) - dot(&l.row(i)[..j], &l.row(j)[..j]);
            if i == j {
                // Aussi faux pour NaN.
                if rest.is_nan() || rest <= 1e-14 * m.at(i, i) {
                    return None;
                }
                l.set(i, i, rest.sqrt());
            } else {
                l.set(i, j, rest / l.at(j, j));
            }
        }
    }
    Some(l)
}

/// Valeurs propres croissantes de `K a = λ M a`, et vecteurs propres en lignes,
/// normés par `aᵀ M a = 1`. `None` si `M` n'est pas définie positive ou si les
/// itérations ne convergent pas.
pub(crate) fn generalized(k: &Matrix, m: &Matrix) -> Option<(Vec<f64>, Matrix)> {
    let n = k.n;
    let l = cholesky(m)?;
    // C = L⁻¹ K L⁻ᵀ : deux descentes, lignes puis colonnes.
    let descend = |b: &Matrix| {
        let mut x = Matrix::zeros(n);
        for i in 0..n {
            let mut line = b.row(i).to_vec();
            for j in 0..i {
                let factor = l.at(i, j);
                for (a, b) in line.iter_mut().zip(x.row(j)) {
                    *a -= factor * b;
                }
            }
            for (j, value) in line.into_iter().enumerate() {
                x.set(i, j, value / l.at(i, i));
            }
        }
        x
    };
    let transpose = |a: &Matrix| {
        let mut t = Matrix::zeros(n);
        for i in 0..n {
            for j in 0..n {
                t.set(j, i, a.at(i, j));
            }
        }
        t
    };
    let c = descend(&transpose(&descend(k)));
    let (values, vectors) = symmetric(c)?;
    // a = L⁻ᵀ y, une ligne par vecteur.
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
    let mut out = Matrix::zeros(n);
    for (rank, &from) in order.iter().enumerate() {
        let mut a = vectors.row(from).to_vec();
        for i in (0..n).rev() {
            a[i] /= l.at(i, i);
            let value = a[i];
            for (a, l) in a[..i].iter_mut().zip(l.row(i)) {
                *a -= value * l;
            }
        }
        out.data[rank * n..(rank + 1) * n].copy_from_slice(&a);
    }
    Some((order.iter().map(|&i| values[i]).collect(), out))
}

/// Valeurs propres d'une matrice symétrique et vecteurs propres en lignes :
/// réduction de Householder à une matrice tridiagonale, puis rotations QL à décalage
/// implicite.
fn symmetric(mut a: Matrix) -> Option<(Vec<f64>, Matrix)> {
    let n = a.n;
    // `q` accumule les réflexions, en lignes : A = Qᵀ T Q.
    let mut q = Matrix::zeros(n);
    for i in 0..n {
        q.set(i, i, 1.0);
    }
    let mut d = vec![0.0; n];
    let mut e = vec![0.0; n];
    for k in 0..n.saturating_sub(2) {
        // Annule la colonne `k` sous la sous-diagonale.
        let mut v: Vec<f64> = (k + 1..n).map(|i| a.at(i, k)).collect();
        let norm = dot(&v, &v).sqrt();
        if norm == 0.0 {
            continue;
        }
        let alpha = if v[0] > 0.0 { -norm } else { norm };
        v[0] -= alpha;
        let square = dot(&v, &v);
        if square == 0.0 {
            continue;
        }
        let beta = 2.0 / square;
        // Partie restante : A ← H A H, avec H = 1 − β v vᵀ.
        let p: Vec<f64> = (k + 1..n)
            .map(|i| beta * dot(&a.row(i)[k + 1..], &v))
            .collect();
        let half = 0.5 * beta * dot(&p, &v);
        let w: Vec<f64> = p.iter().zip(&v).map(|(p, v)| p - half * v).collect();
        for i in 0..v.len() {
            let start = (k + 1 + i) * n + k + 1;
            let line = &mut a.data[start..start + v.len()];
            for ((x, wj), vj) in line.iter_mut().zip(&w).zip(&v) {
                *x -= v[i] * wj + w[i] * vj;
            }
        }
        a.set(k + 1, k, alpha);
        a.set(k, k + 1, alpha);
        // Q ← H Q.
        let mut sums = vec![0.0; n];
        for (i, vi) in v.iter().enumerate() {
            for (s, x) in sums.iter_mut().zip(q.row(k + 1 + i)) {
                *s += beta * vi * x;
            }
        }
        for (i, vi) in v.iter().enumerate() {
            let start = (k + 1 + i) * n;
            for (x, s) in q.data[start..start + n].iter_mut().zip(&sums) {
                *x -= vi * s;
            }
        }
    }
    for i in 0..n {
        d[i] = a.at(i, i);
        if i + 1 < n {
            e[i] = a.at(i + 1, i);
        }
    }
    let scale = d.iter().chain(&e).fold(0.0_f64, |m, x| m.max(x.abs()));
    for l in 0..n {
        for round in 0.. {
            let m = (l..n).find(|&m| m + 1 == n || e[m].abs() <= f64::EPSILON * scale)?;
            if m == l {
                break;
            }
            if round == 60 {
                return None;
            }
            let mut g = (d[l + 1] - d[l]) / (2.0 * e[l]);
            let mut r = g.hypot(1.0);
            g = d[m] - d[l] + e[l] / (g + r.copysign(g));
            let (mut s, mut c, mut p) = (1.0, 1.0, 0.0);
            let mut stopped = false;
            for i in (l..m).rev() {
                let f = s * e[i];
                let b = c * e[i];
                r = f.hypot(g);
                e[i + 1] = r;
                if r == 0.0 {
                    d[i + 1] -= p;
                    e[m] = 0.0;
                    stopped = true;
                    break;
                }
                s = f / r;
                c = g / r;
                g = d[i + 1] - p;
                r = (d[i] - g) * s + 2.0 * c * b;
                p = s * r;
                d[i + 1] = g + p;
                g = c * r - b;
                let (upper, lower) = q.data.split_at_mut((i + 1) * n);
                for (x, y) in upper[i * n..].iter_mut().zip(&mut lower[..n]) {
                    let f = *y;
                    *y = s * *x + c * f;
                    *x = c * *x - s * f;
                }
            }
            if !stopped {
                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }
    }
    Some((d, q))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigenvectors_solve_the_generalized_problem() {
        let n = 30;
        let (mut k, mut m) = (Matrix::zeros(n), Matrix::zeros(n));
        for i in 0..n {
            for j in 0..n {
                let far = i.abs_diff(j) as f64;
                k.set(i, j, (0.3 * (i + j) as f64).cos() / (1.0 + far));
                m.set(i, j, (-far).exp() + if i == j { 1.0 } else { 0.0 });
            }
        }
        let (values, vectors) = generalized(&k, &m).unwrap();
        for (a, value) in values.iter().enumerate() {
            let x = vectors.row(a);
            for i in 0..n {
                assert!((dot(k.row(i), x) - value * dot(m.row(i), x)).abs() < 1e-11);
            }
            for b in 0..n {
                let product: f64 = (0..n).map(|i| x[i] * dot(m.row(i), vectors.row(b))).sum();
                assert!((product - f64::from(u8::from(a == b))).abs() < 1e-11);
            }
        }
        assert!(values.is_sorted());
        m.set(3, 3, -1.0);
        assert!(generalized(&k, &m).is_none());
    }
}
