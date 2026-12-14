//! Maillage de tétraèdres linéaires.

use glam::{DMat3, DVec3};

use crate::DeformableError;

/// Maillage de tétraèdres : positions de repos (m) et sommets de chaque élément.
#[derive(Debug, Clone, PartialEq)]
pub struct TetMesh {
    pub(crate) rest: Vec<DVec3>,
    pub(crate) tets: Vec<[usize; 4]>,
}

impl TetMesh {
    /// Construit un maillage. Refuse un indice hors du maillage, une position non
    /// finie, un élément qui répète un sommet ou de volume (presque) nul.
    pub fn new(rest: Vec<DVec3>, tets: Vec<[usize; 4]>) -> Result<Self, DeformableError> {
        if tets.is_empty() {
            return Err(DeformableError::InvalidMesh("aucun élément"));
        }
        if !rest.iter().all(|p| p.is_finite()) {
            return Err(DeformableError::InvalidMesh("position non finie"));
        }
        for tet in &tets {
            if tet.iter().any(|&i| i >= rest.len()) {
                return Err(DeformableError::InvalidMesh(
                    "indice de sommet hors du maillage",
                ));
            }
            let [a, b, c, d] = *tet;
            let edges = [rest[a] - rest[d], rest[b] - rest[d], rest[c] - rest[d]];
            let scale = edges.iter().map(|e| e.length()).fold(0.0, f64::max);
            let volume = DMat3::from_cols(edges[0], edges[1], edges[2])
                .determinant()
                .abs();
            if volume.is_nan() || volume <= 1e-12 * scale.powi(3) {
                return Err(DeformableError::InvalidMesh("élément dégénéré"));
            }
        }
        Ok(Self { rest, tets })
    }

    /// Bloc `[0, size.x] × [0, size.y] × [0, size.z]` découpé en
    /// `divisions.0 × divisions.1 × divisions.2` cubes, chacun en six tétraèdres
    /// (découpage de Kuhn, conforme d'un cube à l'autre).
    pub fn block(size: DVec3, divisions: (usize, usize, usize)) -> Result<Self, DeformableError> {
        let (nx, ny, nz) = divisions;
        if nx == 0 || ny == 0 || nz == 0 || !(size.is_finite() && size.min_element() > 0.0) {
            return Err(DeformableError::InvalidMesh(
                "bloc : tailles et divisions > 0",
            ));
        }
        let axis = |length: f64, n: usize| -> Vec<f64> {
            (0..=n).map(|i| length * i as f64 / n as f64).collect()
        };
        Self::graded(&axis(size.x, nx), &axis(size.y, ny), &axis(size.z, nz))
    }

    /// Bloc dont les plans de sommets sont aux coordonnées `xs`, `ys`, `zs`
    /// (strictement croissantes, au moins deux chacune) : un maillage **gradué**, plus
    /// fin là où l'on veut de la précision (sous un indenteur par exemple), au prix de
    /// cubes allongés ailleurs. Même découpage de Kuhn que [`Self::block`].
    pub fn graded(xs: &[f64], ys: &[f64], zs: &[f64]) -> Result<Self, DeformableError> {
        let increasing = |v: &[f64]| {
            v.len() >= 2 && v.iter().all(|c| c.is_finite()) && v.windows(2).all(|w| w[0] < w[1])
        };
        if !(increasing(xs) && increasing(ys) && increasing(zs)) {
            return Err(DeformableError::InvalidMesh(
                "maillage gradué : coordonnées finies, strictement croissantes, deux au moins",
            ));
        }
        let (nx, ny, nz) = (xs.len() - 1, ys.len() - 1, zs.len() - 1);
        let index = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
        let mut rest = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
        for z in zs {
            for y in ys {
                for x in xs {
                    rest.push(DVec3::new(*x, *y, *z));
                }
            }
        }
        // Six chemins de (0,0,0) à (1,1,1) le long des arêtes du cube.
        const PATHS: [[usize; 3]; 6] = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let mut tets = Vec::with_capacity(6 * nx * ny * nz);
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    for path in PATHS {
                        let mut corner = [i, j, k];
                        let mut tet = [index(i, j, k); 4];
                        for (step, &axis) in path.iter().enumerate() {
                            corner[axis] += 1;
                            tet[step + 1] = index(corner[0], corner[1], corner[2]);
                        }
                        tets.push(tet);
                    }
                }
            }
        }
        Self::new(rest, tets)
    }

    /// Positions de repos (m).
    pub fn rest(&self) -> &[DVec3] {
        &self.rest
    }

    /// Sommets de chaque tétraèdre.
    pub fn tets(&self) -> &[[usize; 4]] {
        &self.tets
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_graded_block_tiles_its_volume_and_matches_the_uniform_block() {
        let uniform = TetMesh::block(DVec3::new(1.0, 2.0, 3.0), (2, 4, 3)).unwrap();
        let same = TetMesh::graded(
            &[0.0, 0.5, 1.0],
            &[0.0, 0.5, 1.0, 1.5, 2.0],
            &[0.0, 1.0, 2.0, 3.0],
        )
        .unwrap();
        assert_eq!(uniform.rest(), same.rest());
        assert_eq!(uniform.tets(), same.tets());
        // Maillage gradué : le volume des tétraèdres vaut celui du bloc.
        let graded = TetMesh::graded(&[0.0, 0.1, 0.5, 2.0], &[0.0, 1.0], &[0.0, 0.2, 1.0]).unwrap();
        let volume: f64 = graded
            .tets()
            .iter()
            .map(|t| {
                let r = |k: usize| graded.rest()[t[k]];
                ((r(1) - r(0)).cross(r(2) - r(0)).dot(r(3) - r(0))).abs() / 6.0
            })
            .sum();
        assert!((volume - 2.0 * 1.0 * 1.0).abs() < 1e-12, "{volume}");
        assert!(TetMesh::graded(&[0.0], &[0.0, 1.0], &[0.0, 1.0]).is_err());
        assert!(TetMesh::graded(&[0.0, 0.0], &[0.0, 1.0], &[0.0, 1.0]).is_err());
    }

    #[test]
    fn a_block_fills_its_volume_with_valid_tetrahedra() {
        let mesh = TetMesh::block(DVec3::new(2.0, 1.0, 0.5), (4, 2, 2)).unwrap();
        assert_eq!(mesh.tets().len(), 6 * 4 * 2 * 2);
        assert_eq!(mesh.rest().len(), 5 * 3 * 3);
        let volume: f64 = mesh
            .tets()
            .iter()
            .map(|&[a, b, c, d]| {
                let r = mesh.rest();
                DMat3::from_cols(r[a] - r[d], r[b] - r[d], r[c] - r[d])
                    .determinant()
                    .abs()
                    / 6.0
            })
            .sum();
        assert!((volume - 1.0).abs() <= 1e-12, "{volume}");
    }

    #[test]
    fn invalid_meshes_are_refused() {
        let flat = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::new(1.0, 1.0, 0.0)];
        assert!(TetMesh::new(flat.clone(), vec![[0, 1, 2, 3]]).is_err());
        assert!(TetMesh::new(flat.clone(), vec![[0, 1, 2, 9]]).is_err());
        assert!(TetMesh::new(flat, vec![]).is_err());
        assert!(TetMesh::block(DVec3::ZERO, (1, 1, 1)).is_err());
        assert!(TetMesh::block(DVec3::ONE, (0, 1, 1)).is_err());
    }
}
