//! Grille, bords et opérateur spatial `∇·(b ∇u) / a`.

use engine_core::DVec3;

use crate::{Medium, WaveError};

/// Grille régulière de nœuds ; le nœud `[0, 0, 0]` est à l'origine. Un axe d'un
/// seul nœud est ignoré : `[n, 1, 1]` est un problème à une dimension.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    nodes: [usize; 3],
    spacing: f64,
}

impl Grid {
    /// `nodes` nœuds par axe (1, ou au moins 3), espacés de `spacing` (m).
    pub fn new(nodes: [usize; 3], spacing: f64) -> Result<Self, WaveError> {
        if nodes.iter().any(|&n| n == 0 || n == 2) || nodes == [1; 3] {
            return Err(WaveError::InvalidGrid(
                "un nœud ou au moins trois par axe, et au moins un axe étendu",
            ));
        }
        if nodes[0]
            .checked_mul(nodes[1])
            .and_then(|n| n.checked_mul(nodes[2]))
            .is_none()
        {
            return Err(WaveError::InvalidGrid("trop de nœuds"));
        }
        if !(spacing.is_finite() && spacing > 0.0) {
            return Err(WaveError::InvalidGrid("espacement strictement positif"));
        }
        Ok(Self { nodes, spacing })
    }

    /// Nombre total de nœuds.
    #[allow(clippy::len_without_is_empty)] // une grille n'est jamais vide
    pub fn len(&self) -> usize {
        self.nodes.iter().product()
    }

    /// Espacement des nœuds, en m.
    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    /// Indice du nœud, ou `None` hors de la grille. `x` varie le plus vite.
    pub fn index(&self, node: [usize; 3]) -> Option<usize> {
        let [nx, ny, _] = self.nodes;
        (0..3)
            .all(|axis| node[axis] < self.nodes[axis])
            .then(|| node[0] + nx * (node[1] + ny * node[2]))
    }

    /// Position du nœud d'indice `index`, en m.
    pub fn position(&self, index: usize) -> DVec3 {
        let [i, j, k] = self.coordinates(index);
        DVec3::new(i as f64, j as f64, k as f64) * self.spacing
    }

    pub(crate) fn coordinates(&self, index: usize) -> [usize; 3] {
        let [nx, ny, _] = self.nodes;
        [index % nx, index / nx % ny, index / (nx * ny)]
    }

    fn strides(&self) -> [usize; 3] {
        [1, self.nodes[0], self.nodes[0] * self.nodes[1]]
    }

    /// Part de maille du nœud le long d'un axe : `½` au bord, `1` ailleurs.
    fn weight(&self, axis: usize, coordinate: usize) -> f64 {
        let n = self.nodes[axis];
        if n > 1 && (coordinate == 0 || coordinate == n - 1) {
            0.5
        } else {
            1.0
        }
    }

    /// Volume associé au nœud (m³ en 3D, m² en 2D, m en 1D).
    pub(crate) fn volume(&self, index: usize) -> f64 {
        let at = self.coordinates(index);
        (0..3)
            .filter(|&axis| self.nodes[axis] > 1)
            .map(|axis| self.weight(axis, at[axis]) * self.spacing)
            .product()
    }
}

/// Comportement d'un bord de la grille.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    /// Flux nul, `∂u/∂n = 0` : réflexion sans changement de signe (paroi rigide
    /// pour une pression, quai vertical pour une vague).
    Free,
    /// `u = 0` : réflexion avec changement de signe (corde attachée, conducteur
    /// parfait pour le champ électrique).
    Fixed,
    /// L'onde sort : `∂u/∂t + c ∂u/∂n = 0`. Exact en incidence normale ; réfléchit
    /// d'autant plus que l'onde arrive en biais.
    Absorbing,
}

/// Grille, milieu, bords et amortissement : tout ce qui ne change pas pendant la
/// propagation.
#[derive(Debug, Clone)]
pub struct Domain {
    grid: Grid,
    /// `a` à chaque nœud.
    inertia: Vec<f64>,
    /// `1 / a`, ou 0 si le nœud est tenu à `u = 0`.
    mobility: Vec<f64>,
    /// `b / dx²` entre le nœud et son suivant sur chaque axe ; 0 sans suivant.
    links: [Vec<f64>; 3],
    /// Taux d'amortissement (1/s) : milieu et bords absorbants.
    damping: Vec<f64>,
    max_time_step: f64,
}

impl Domain {
    /// `medium` donne le milieu en chaque point (m) ; `edges[axe]` les bords du
    /// côté des petites puis des grandes coordonnées (ignorés pour un axe d'un
    /// seul nœud) ; `damping` est `γ ≥ 0` en 1/s : une onde libre décroît en
    /// `exp(−γ t / 2)`.
    ///
    /// Entre deux nœuds, `b` est la moyenne harmonique, adaptée aux sauts de
    /// milieu.
    pub fn new(
        grid: Grid,
        medium: impl Fn(DVec3) -> Medium,
        edges: [[Edge; 2]; 3],
        damping: f64,
    ) -> Result<Self, WaveError> {
        if !(damping.is_finite() && damping >= 0.0) {
            return Err(WaveError::InvalidInput("amortissement positif ou nul"));
        }
        let media: Vec<Medium> = (0..grid.len()).map(|i| medium(grid.position(i))).collect();
        let strides = grid.strides();
        let mut domain = Self {
            grid,
            inertia: media.iter().map(Medium::inertia).collect(),
            mobility: media.iter().map(|m| 1.0 / m.inertia()).collect(),
            links: std::array::from_fn(|_| vec![0.0; media.len()]),
            damping: vec![damping; media.len()],
            max_time_step: 0.0,
        };
        for (i, here) in media.iter().enumerate() {
            let at = grid.coordinates(i);
            for axis in (0..3).filter(|&axis| grid.nodes[axis] > 1) {
                let last = grid.nodes[axis] - 1;
                if at[axis] < last {
                    let (p, q) = (here.stiffness(), media[i + strides[axis]].stiffness());
                    domain.links[axis][i] =
                        2.0 / (1.0 / p + 1.0 / q) / (grid.spacing * grid.spacing);
                }
                let edge = match at[axis] {
                    0 => edges[axis][0],
                    n if n == last => edges[axis][1],
                    _ => continue,
                };
                match edge {
                    Edge::Free => {}
                    Edge::Fixed => domain.mobility[i] = 0.0,
                    // Flux sortant √(a b) ∂u/∂t, réparti sur la demi-maille du bord.
                    Edge::Absorbing => domain.damping[i] += 2.0 * here.speed() / grid.spacing,
                }
            }
        }
        // Cercles de Gershgorin : la plus grande valeur propre de l'opérateur est
        // au plus deux fois la plus grande somme des liens d'un nœud. Le
        // saute-mouton est stable si `λ dt² ≤ 4`.
        let largest = (0..media.len())
            .map(|i| {
                let links: f64 = domain.neighbours(i).map(|(_, link)| link).sum();
                2.0 * links * domain.mobility[i]
            })
            .fold(0.0, f64::max);
        domain.max_time_step = 2.0 / largest.sqrt();
        if !(domain.max_time_step.is_finite() && domain.max_time_step > 0.0) {
            return Err(WaveError::InvalidInput(
                "aucun nœud libre, ou grandeurs hors de portée des f64",
            ));
        }
        Ok(domain)
    }

    /// La grille.
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// Plus grand pas de temps stable, en s : `dx / (c √d)` en dimension `d` pour
    /// un milieu uniforme.
    pub fn max_time_step(&self) -> f64 {
        self.max_time_step
    }

    /// Vrai si le nœud est sur un bord [`Edge::Fixed`].
    pub(crate) fn is_fixed(&self, index: usize) -> bool {
        self.mobility[index] == 0.0
    }

    pub(crate) fn inertia(&self, index: usize) -> f64 {
        self.inertia[index]
    }

    pub(crate) fn damping(&self, index: usize) -> f64 {
        self.damping[index]
    }

    /// Voisins du nœud et leur lien, rapporté à la part de maille du nœud.
    fn neighbours(&self, index: usize) -> impl Iterator<Item = (usize, f64)> {
        let at = self.grid.coordinates(index);
        let strides = self.grid.strides();
        (0..3).flat_map(move |axis| {
            let scale = 1.0 / self.grid.weight(axis, at[axis]);
            let links = &self.links[axis];
            let before = (at[axis] > 0).then(|| {
                let j = index - strides[axis];
                (j, scale * links[j])
            });
            let after = (at[axis] + 1 < self.grid.nodes[axis])
                .then(|| (index + strides[axis], scale * links[index]));
            before.into_iter().chain(after)
        })
    }

    /// `∇·(b ∇u) / a` au nœud ; 0 pour un nœud tenu.
    pub(crate) fn acceleration(&self, u: &[f64], index: usize) -> f64 {
        let here = u[index];
        let flux: f64 = self
            .neighbours(index)
            .map(|(j, link)| link * (u[j] - here))
            .sum();
        flux * self.mobility[index]
    }

    /// `Σ b ∇u·∇w × volume` sur les liens partant du nœud vers ses suivants.
    pub(crate) fn link_product(&self, u: &[f64], w: &[f64], index: usize) -> f64 {
        let at = self.grid.coordinates(index);
        let strides = self.grid.strides();
        let volume = self.grid.volume(index);
        (0..3)
            .filter(|&axis| at[axis] + 1 < self.grid.nodes[axis])
            .map(|axis| {
                let j = index + strides[axis];
                self.links[axis][index] * volume / self.grid.weight(axis, at[axis])
                    * (u[j] - u[index])
                    * (w[j] - w[index])
            })
            .sum()
    }
}
