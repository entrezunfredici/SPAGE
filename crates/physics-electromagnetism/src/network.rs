//! Courants continus d'un réseau : lois de Kirchhoff et d'Ohm, par les potentiels des nœuds.

use crate::ElectricError;

/// Une branche entre deux nœuds : une résistance, et une source en série s'il y en a une.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Branch {
    /// Nœud de départ et nœud d'arrivée. Un courant positif va du premier au second.
    pub ends: [usize; 2],
    /// Résistance, en Ω, strictement positive.
    pub resistance: f64,
    /// Tension de la source, en V ; positive, elle pousse le courant vers l'arrivée.
    pub emf: f64,
}

/// L'état d'un réseau.
#[derive(Debug, Clone, PartialEq)]
pub struct Flow {
    /// Potentiel de chaque nœud, en V. Dans chaque partie reliée, un nœud vaut zéro.
    pub potentials: Vec<f64>,
    /// Courant de chaque branche, en A.
    pub currents: Vec<f64>,
}

/// Potentiels et courants d'un réseau de `nodes` nœuds.
///
/// À chaque nœud, la somme des courants est nulle : `Σ (Vᵢ − Vⱼ + E)/R = 0`. La matrice est
/// symétrique et définie positive une fois un potentiel fixé par partie reliée ; elle est
/// résolue par Cholesky, en `n³/6` opérations.
pub fn solve(nodes: usize, branches: &[Branch]) -> Result<Flow, ElectricError> {
    for branch in branches {
        let [a, b] = branch.ends;
        if a >= nodes || b >= nodes || a == b {
            return Err(ElectricError::InvalidInput("deux nœuds différents"));
        }
        if !(branch.resistance.is_finite() && branch.resistance > 0.0 && branch.emf.is_finite()) {
            return Err(ElectricError::InvalidInput(
                "résistance strictement positive et tension finie",
            ));
        }
    }
    // Premier nœud de chaque partie reliée : son potentiel est la référence.
    let mut root: Vec<usize> = (0..nodes).collect();
    fn find(root: &mut [usize], mut i: usize) -> usize {
        while root[i] != i {
            root[i] = root[root[i]];
            i = root[i];
        }
        i
    }
    for branch in branches {
        let [a, b] = branch.ends.map(|end| find(&mut root, end));
        root[a.max(b)] = a.min(b);
    }
    // Rang de chaque nœud dans la matrice ; aucun pour une référence.
    let mut count = 0;
    let rank: Vec<Option<usize>> = (0..nodes)
        .map(|i| {
            (root[i] != i).then(|| {
                count += 1;
                count - 1
            })
        })
        .collect();
    let n = count;
    let mut matrix = vec![0.0; n * n];
    let mut known = vec![0.0; n];
    for branch in branches {
        let conductance = 1.0 / branch.resistance;
        let [a, b] = branch.ends.map(|end| rank[end]);
        for (end, sign) in [(a, -1.0), (b, 1.0)] {
            if let Some(i) = end {
                matrix[i * n + i] += conductance;
                known[i] += sign * conductance * branch.emf;
            }
        }
        if let (Some(i), Some(j)) = (a, b) {
            matrix[i * n + j] -= conductance;
            matrix[j * n + i] -= conductance;
        }
    }
    // Cholesky, dans le triangle bas.
    for j in 0..n {
        let full = matrix[j * n + j];
        let pivot = full - (0..j).map(|k| matrix[j * n + k].powi(2)).sum::<f64>();
        if pivot <= 1e-14 * full {
            return Err(ElectricError::Singular);
        }
        let pivot = pivot.sqrt();
        matrix[j * n + j] = pivot;
        for i in j + 1..n {
            let sum: f64 = (0..j).map(|k| matrix[i * n + k] * matrix[j * n + k]).sum();
            matrix[i * n + j] = (matrix[i * n + j] - sum) / pivot;
        }
    }
    for i in 0..n {
        let sum: f64 = (0..i).map(|k| matrix[i * n + k] * known[k]).sum();
        known[i] = (known[i] - sum) / matrix[i * n + i];
    }
    for i in (0..n).rev() {
        let sum: f64 = (i + 1..n).map(|k| matrix[k * n + i] * known[k]).sum();
        known[i] = (known[i] - sum) / matrix[i * n + i];
    }
    let potentials: Vec<f64> = rank.iter().map(|r| r.map_or(0.0, |i| known[i])).collect();
    let currents = (branches.iter())
        .map(|branch| {
            let [a, b] = branch.ends.map(|end| potentials[end]);
            (a - b + branch.emf) / branch.resistance
        })
        .collect();
    Ok(Flow {
        potentials,
        currents,
    })
}
