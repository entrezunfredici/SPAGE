//! Chaleur : conduction (Fourier) et dilatation thermique libre.
//!
//! Conduction : `ρ c ∂T/∂t = ∇·(k ∇T) + q`, éléments linéaires, capacité
//! concentrée `C_i = Σ ρ c W / 4`, conductance d'élément `k W G Gᵀ` avec `G` les
//! gradients des fonctions de forme, Euler implicite (inconditionnellement
//! stable). Dilatation : `F = F_e (s I)`, `s = 1 + α ΔT` par élément (température
//! moyenne de ses quatre sommets). Couplage **dans un sens** : la température
//! dilate le solide ; la chaleur de déformation (effet thermoélastique) est
//! négligée.

use glam::DVec3;

use crate::solve::Solid;
use crate::{DeformableError, Thermal};

impl Solid {
    fn thermal_properties(&self) -> Result<Thermal, DeformableError> {
        self.material
            .thermal()
            .copied()
            .ok_or(DeformableError::InvalidMaterial(
                "ce matériau n'a pas de propriétés thermiques",
            ))
    }

    fn check_temperatures(&self, temperatures: &[f64]) -> Result<(), DeformableError> {
        if temperatures.len() != self.mesh.rest.len()
            || !temperatures.iter().all(|t| t.is_finite() && *t > 0.0)
        {
            return Err(DeformableError::InvalidInput(
                "températures : une par sommet, finies et strictement positives (K)",
            ));
        }
        Ok(())
    }

    /// Capacité thermique concentrée de chaque sommet (J/K).
    pub fn heat_capacities(&self) -> Result<Vec<f64>, DeformableError> {
        let c = self.thermal_properties()?.specific_heat();
        Ok(self.masses.iter().map(|m| m * c).collect())
    }

    /// Énergie thermique `Σ C_i (T_i − T_ref)` (J) relative à `reference` (K).
    pub fn thermal_energy(
        &self,
        temperatures: &[f64],
        reference: f64,
    ) -> Result<f64, DeformableError> {
        self.check_temperatures(temperatures)?;
        let capacities = self.heat_capacities()?;
        Ok(capacities
            .iter()
            .zip(temperatures)
            .map(|(c, t)| c * (t - reference))
            .sum())
    }

    /// Fixe la dilatation thermique : chaque élément se dilate de
    /// `s = 1 + α (T̄ − reference)`, `T̄` moyenne de ses sommets. Refuse un
    /// facteur `s ≤ 0`.
    pub fn set_temperatures(
        &mut self,
        temperatures: &[f64],
        reference: f64,
    ) -> Result<(), DeformableError> {
        self.check_temperatures(temperatures)?;
        let alpha = self.thermal_properties()?.expansion();
        if !(reference.is_finite() && reference > 0.0) {
            return Err(DeformableError::InvalidInput(
                "température de référence finie et strictement positive (K)",
            ));
        }
        let stretches: Vec<f64> = self
            .elements
            .iter()
            .map(|e| {
                let mean = e.nodes.iter().map(|&n| temperatures[n]).sum::<f64>() / 4.0;
                1.0 + alpha * (mean - reference)
            })
            .collect();
        if stretches.iter().any(|s| s.is_nan() || *s <= 0.0) {
            return Err(DeformableError::InvalidInput(
                "dilatation thermique excessive : facteur d'étirement négatif ou nul",
            ));
        }
        for (e, s) in self.elements.iter_mut().zip(stretches) {
            e.stretch = s;
        }
        Ok(())
    }

    /// `out = K_T t` : conductance appliquée à un champ de température.
    fn conduct(&self, k: f64, t: &[f64], out: &mut [f64]) {
        let parts = self.compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let rows = [e.dm_inv.x_axis, e.dm_inv.y_axis, e.dm_inv.z_axis];
            let g = [
                DVec3::new(rows[0].x, rows[1].x, rows[2].x),
                DVec3::new(rows[0].y, rows[1].y, rows[2].y),
                DVec3::new(rows[0].z, rows[1].z, rows[2].z),
            ];
            let gradients = [g[0], g[1], g[2], -(g[0] + g[1] + g[2])];
            let flux: DVec3 = e
                .nodes
                .iter()
                .zip(&gradients)
                .map(|(&n, grad)| t[n] * *grad)
                .sum();
            std::array::from_fn(|c| k * e.volume * gradients[c].dot(flux))
        });
        self.incidence.gather(&self.compute, &parts, out);
    }

    /// Avance les températures `temperatures` (K) d'un pas `time_step` (s) par
    /// Euler implicite : `(C/h + K_T) T' = (C/h) T + q`, où `heat` est la
    /// puissance injectée en chaque sommet (W). Les sommets de `fixed` sont
    /// maintenus à la température donnée. Un bord sans condition est isolé.
    pub fn conduct_heat(
        &self,
        temperatures: &mut [f64],
        heat: &[f64],
        fixed: &[(usize, f64)],
        time_step: f64,
    ) -> Result<(), DeformableError> {
        let thermal = self.thermal_properties()?;
        self.check_temperatures(temperatures)?;
        let n = temperatures.len();
        if heat.len() != n || !heat.iter().all(|q| q.is_finite()) {
            return Err(DeformableError::InvalidInput(
                "puissances : une par sommet, valeurs finies",
            ));
        }
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(DeformableError::InvalidInput(
                "le pas de temps doit être fini et strictement positif",
            ));
        }
        let mut pinned = vec![None; n];
        for &(node, value) in fixed {
            if node >= n || !(value.is_finite() && value > 0.0) {
                return Err(DeformableError::InvalidInput(
                    "sommet imposé inconnu ou température invalide",
                ));
            }
            pinned[node] = Some(value);
        }
        let k = thermal.conductivity();
        let capacities = self.heat_capacities()?;
        let shift: Vec<f64> = capacities.iter().map(|c| c / time_step).collect();

        // Inconnues : sommets libres. Les imposés passent au second membre.
        let mut t_new: Vec<f64> = temperatures.to_vec();
        for (i, p) in pinned.iter().enumerate() {
            if let Some(v) = p {
                t_new[i] = *v;
            }
        }
        let mut applied = vec![0.0; n];
        self.conduct(k, &t_new, &mut applied);
        let mut rhs: Vec<f64> = (0..n)
            .map(|i| shift[i] * temperatures[i] + heat[i] - applied[i] - shift[i] * t_new[i])
            .collect();
        for (r, p) in rhs.iter_mut().zip(&pinned) {
            if p.is_some() {
                *r = 0.0;
            }
        }
        // `(S + K_T) δ = rhs` sur les libres, `T' = T_imposée + δ`.
        let operator = |v: &[f64], out: &mut [f64]| {
            self.conduct(k, v, out);
            for i in 0..n {
                out[i] += shift[i] * v[i];
            }
            for (o, p) in out.iter_mut().zip(&pinned) {
                if p.is_some() {
                    *o = 0.0;
                }
            }
        };
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let mut delta = vec![0.0; n];
        let mut r = rhs.clone();
        let mut p = r.clone();
        let mut ap = vec![0.0; n];
        let mut rr = dot(&r, &r);
        let stop = 1e-28 * rr.max(f64::MIN_POSITIVE);
        let mut converged = rr <= stop;
        for _ in 0..(10 * n + 100) {
            if converged {
                break;
            }
            operator(&p, &mut ap);
            let alpha = rr / dot(&p, &ap);
            for i in 0..n {
                delta[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
            }
            let next = dot(&r, &r);
            converged = next <= stop;
            let beta = next / rr;
            rr = next;
            for i in 0..n {
                p[i] = r[i] + beta * p[i];
            }
        }
        if !converged {
            return Err(DeformableError::NotConverged("conduction"));
        }
        for i in 0..n {
            temperatures[i] = t_new[i] + delta[i];
        }
        Ok(())
    }
}
