//! Élément tétraédrique linéaire, élasticité corotationnelle.
//!
//! Formules : Sifakis et Barbič, *FEM Simulation of 3D Deformable Solids*
//! (SIGGRAPH 2012), §3.4 et §4 ; Müller et Gross, *Interactive Virtual
//! Materials* (2004), §2.3 pour la rigidité tournée de l'élément.

use glam::{DMat3, DVec3};

use crate::{DeformableError, Material, TetMesh};

/// Données de repos d'un tétraèdre.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Element {
    pub(crate) nodes: [usize; 4],
    /// Inverse de `D_m = [Y₀−Y₃, Y₁−Y₃, Y₂−Y₃]`.
    pub(crate) dm_inv: DMat3,
    /// Volume au repos (m³).
    pub(crate) volume: f64,
    /// Dilatation thermique libre `s = 1 + α ΔT` : `F = F_e (s I)`.
    pub(crate) stretch: f64,
}

pub(crate) fn elements(mesh: &TetMesh) -> Vec<Element> {
    mesh.tets
        .iter()
        .map(|&nodes| {
            let [a, b, c, d] = nodes;
            let dm = DMat3::from_cols(
                mesh.rest[a] - mesh.rest[d],
                mesh.rest[b] - mesh.rest[d],
                mesh.rest[c] - mesh.rest[d],
            );
            Element {
                nodes,
                dm_inv: dm.inverse(),
                volume: dm.determinant().abs() / 6.0,
                stretch: 1.0,
            }
        })
        .collect()
}

/// Gradient de déformation `F = D_s D_m⁻¹`.
pub(crate) fn gradient(element: &Element, x: &[DVec3]) -> DMat3 {
    let [a, b, c, d] = element.nodes;
    DMat3::from_cols(x[a] - x[d], x[b] - x[d], x[c] - x[d]) * element.dm_inv
}

/// Rotation `R` de la décomposition polaire `F = R S`, par l'itération de
/// Higham `R ← ½ (γ R + γ⁻¹ R⁻ᵀ)` avec mise à l'échelle. Refuse `det F ≤ 0`.
pub(crate) fn rotation(f: DMat3) -> Option<DMat3> {
    let det = f.determinant();
    if det.is_nan() || det <= 0.0 {
        return None;
    }
    let norm = |m: DMat3| m.to_cols_array().iter().map(|v| v * v).sum::<f64>().sqrt();
    let mut r = f;
    for _ in 0..60 {
        let inverse_t = r.inverse().transpose();
        let gamma = (norm(inverse_t) / norm(r)).sqrt();
        let next = (r * gamma + inverse_t * (1.0 / gamma)) * 0.5;
        let change = norm(next - r);
        r = next;
        if change <= 1e-15 * norm(r) {
            return Some(r);
        }
    }
    Some(r)
}

fn trace(m: DMat3) -> f64 {
    m.x_axis.x + m.y_axis.y + m.z_axis.z
}

/// Énergie élastique (J) : `Σ W (μ ‖F − R‖² + (λ/2) tr²(Rᵀ F − I))`.
pub(crate) fn energy(
    elements: &[Element],
    material: &Material,
    x: &[DVec3],
) -> Result<f64, DeformableError> {
    let (mu, lambda) = (material.mu(), material.lambda());
    let mut total = 0.0;
    for (i, e) in elements.iter().enumerate() {
        // Part élastique du gradient : `F_e = F / s` ; énergie par volume au repos
        // `s³ Ψ(F_e)` (le volume sans contrainte vaut `s³ W`).
        let f = gradient(e, x) * (1.0 / e.stretch);
        let r = rotation(f).ok_or(DeformableError::InvertedElement(i))?;
        let diff = f - r;
        let squared: f64 = diff.to_cols_array().iter().map(|v| v * v).sum();
        let t = trace(r.transpose() * f - DMat3::IDENTITY);
        total += e.stretch.powi(3) * e.volume * (mu * squared + 0.5 * lambda * t * t);
    }
    Ok(total)
}

/// Force élastique de chaque sommet (N) ; rend aussi les rotations des éléments.
///
/// `P = 2 μ (F − R) + λ tr(Rᵀ F − I) R`, `H = −W P D_m⁻ᵀ`, `f₃ = −f₀ − f₁ − f₂`.
pub(crate) fn forces(
    elements: &[Element],
    material: &Material,
    x: &[DVec3],
    out: &mut [DVec3],
) -> Result<Vec<DMat3>, DeformableError> {
    let (mu, lambda) = (material.mu(), material.lambda());
    out.fill(DVec3::ZERO);
    let mut rotations = Vec::with_capacity(elements.len());
    for (i, e) in elements.iter().enumerate() {
        let f = gradient(e, x) * (1.0 / e.stretch);
        let r = rotation(f).ok_or(DeformableError::InvertedElement(i))?;
        let p = (f - r) * (2.0 * mu) + r * (lambda * trace(r.transpose() * f - DMat3::IDENTITY));
        // `∂(s³ Ψ(F/s))/∂F = s² P(F_e)`.
        let h = -(p * e.dm_inv.transpose()) * (e.volume * e.stretch * e.stretch);
        let [a, b, c, d] = e.nodes;
        out[a] += h.x_axis;
        out[b] += h.y_axis;
        out[c] += h.z_axis;
        out[d] -= h.x_axis + h.y_axis + h.z_axis;
        rotations.push(r);
    }
    Ok(rotations)
}

/// Produit `K δ` (N), avec `K = −∂f/∂x` linéarisée à rotations **fixées** :
/// `dP = R [2 μ sym(Rᵀ dF) + λ tr(Rᵀ dF) I]`, symétrique et semi-définie
/// positive (Müller et Gross : `K_e = R K₀ Rᵀ`).
pub(crate) fn stiffness_apply(
    elements: &[Element],
    material: &Material,
    rotations: &[DMat3],
    delta: &[DVec3],
    out: &mut [DVec3],
) {
    let (mu, lambda) = (material.mu(), material.lambda());
    out.fill(DVec3::ZERO);
    for (e, r) in elements.iter().zip(rotations) {
        let [a, b, c, d] = e.nodes;
        let d_ds = DMat3::from_cols(
            delta[a] - delta[d],
            delta[b] - delta[d],
            delta[c] - delta[d],
        );
        let d_f = d_ds * e.dm_inv;
        let local = r.transpose() * d_f;
        let sym = (local + local.transpose()) * 0.5;
        let d_p = *r * (sym * (2.0 * mu) + DMat3::IDENTITY * (lambda * trace(local)));
        // `K δ = −df` avec `dH = −W dP D_m⁻ᵀ` : le signe s'annule.
        // `d(s² P(F/s)) = s dP(F_e; dF)`.
        let h = (d_p * e.dm_inv.transpose()) * (e.volume * e.stretch);
        out[a] += h.x_axis;
        out[b] += h.y_axis;
        out[c] += h.z_axis;
        out[d] -= h.x_axis + h.y_axis + h.z_axis;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    #[test]
    fn the_polar_rotation_recovers_a_rotation_times_a_stretch() {
        let q = DQuat::from_axis_angle(DVec3::new(1.0, 2.0, -1.0).normalize(), 0.9);
        let stretch = DMat3::from_cols(
            DVec3::new(1.2, 0.1, 0.0),
            DVec3::new(0.1, 0.9, 0.05),
            DVec3::new(0.0, 0.05, 1.1),
        );
        let r = rotation(DMat3::from_quat(q) * stretch).unwrap();
        let expected = DMat3::from_quat(q);
        assert!(
            (r - expected)
                .to_cols_array()
                .iter()
                .all(|v| v.abs() <= 1e-13)
        );
        assert!(rotation(DMat3::from_diagonal(DVec3::new(1.0, 1.0, -1.0))).is_none());
    }
}
