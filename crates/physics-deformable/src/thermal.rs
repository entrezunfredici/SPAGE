//! Chaleur : conduction (Fourier) et dilatation thermique libre.
//!
//! Conduction : `ρ c ∂T/∂t = ∇·(k ∇T) + q`, éléments linéaires, capacité
//! concentrée `C_i = Σ ρ c W / 4`, conductance d'élément `k W G Gᵀ` avec `G` les
//! gradients des fonctions de forme, Euler implicite (inconditionnellement
//! stable). Dilatation : `F = F_e (s I)`, `s = 1 + ε(T̄)` par élément (`T̄` :
//! température moyenne de ses quatre sommets, `ε = α ΔT` ou `∫ α dθ`). Couplage
//! **dans les deux sens** : la température dilate le solide (et fait varier son
//! module de Young, `E(T̄)`) ; la déformation produit de la chaleur
//! ([`Solid::mechanical_heat`] : effet thermoélastique et dissipation de
//! l'amortissement).
//!
//! **Propriétés variables** (`Curve`) : la conduction devient non linéaire. Forme
//! enthalpie, `m_i [h(T'_i) − h(T_i)] / Δt + (K(T') T')_i = q_i` avec
//! `h(T) = ∫ c dθ` (l'énergie est conservée quelle que soit `c(T)`), résolue par
//! Newton sur la capacité (`dh/dT = c`) et point fixe sur la conductivité
//! (`k` de chaque élément évaluée à sa température moyenne de l'itération).

use glam::DVec3;

use crate::element;
use crate::solve::{Scheme, Solid, State};
use crate::{DeformableError, Thermal};

impl Solid {
    fn thermal_properties(&self) -> Result<Thermal, DeformableError> {
        self.material
            .thermal()
            .cloned()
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

    /// Énergie thermique `Σ m_i ∫_{T_ref}^{T_i} c dθ` (J) relative à `reference` (K) :
    /// `Σ C_i (T_i − T_ref)` si `c` est constante.
    pub fn thermal_energy(
        &self,
        temperatures: &[f64],
        reference: f64,
    ) -> Result<f64, DeformableError> {
        self.check_temperatures(temperatures)?;
        let thermal = self.thermal_properties()?;
        Ok(self
            .masses
            .iter()
            .zip(temperatures)
            .map(|(m, t)| m * thermal.enthalpy_change(reference, *t))
            .sum())
    }

    /// Fixe la dilatation thermique : chaque élément se dilate de
    /// `s = 1 + ε(T̄)`, `ε = α (T̄ − reference)` ou `∫_{reference}^{T̄} α dθ`
    /// (`T̄` : moyenne de ses sommets), et prend le module `E · f(T̄)` si le
    /// matériau a un facteur de réduction. Refuse un facteur `s ≤ 0`.
    pub fn set_temperatures(
        &mut self,
        temperatures: &[f64],
        reference: f64,
    ) -> Result<(), DeformableError> {
        self.check_temperatures(temperatures)?;
        let thermal = self.thermal_properties()?;
        if !(reference.is_finite() && reference > 0.0) {
            return Err(DeformableError::InvalidInput(
                "température de référence finie et strictement positive (K)",
            ));
        }
        let means: Vec<f64> = self
            .elements
            .iter()
            .map(|e| e.nodes.iter().map(|&n| temperatures[n]).sum::<f64>() / 4.0)
            .collect();
        let stretches: Vec<f64> = means
            .iter()
            .map(|mean| 1.0 + thermal.thermal_strain(*mean, reference))
            .collect();
        if stretches.iter().any(|s| s.is_nan() || *s <= 0.0) {
            return Err(DeformableError::InvalidInput(
                "dilatation thermique excessive : facteur d'étirement négatif ou nul",
            ));
        }
        for ((e, s), mean) in self.elements.iter_mut().zip(stretches).zip(means) {
            e.stretch = s;
            e.modulus = self.material.young_factor_at(mean);
        }
        Ok(())
    }

    /// `out = K_T t` : conductance appliquée à un champ de température.
    fn conduct(&self, k: &(impl Fn(usize) -> f64 + Sync), t: &[f64], out: &mut [f64]) {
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
            {
                let k = k(i);
                std::array::from_fn(|c| k * e.volume * gradients[c].dot(flux))
            }
        });
        self.incidence.gather(&self.compute, &parts, out);
    }

    /// Chaleur produite par la mécanique pendant un pas `time_step` de `before` à
    /// `after` (fait par `scheme`), en W par sommet : à ajouter à la puissance
    /// donnée au pas thermique suivant ([`Self::heat_step`]).
    ///
    /// - **Effet thermoélastique** : `T ∂²ψ/∂T∂F : Ḟ` par volume au repos, avec
    ///   `ψ = f(T) s(T)³ Ψ(F/s)` l'énergie qu'utilise la mécanique, soit
    ///   `T̄ W (f' g + f s' ∂g/∂s) : ΔF` sur le pas (`g = s² P(F/s)`, `F` au milieu
    ///   du pas, `T̄` au début). En petites déformations : `−T (3 K α) tr ε̇` ; une
    ///   compression chauffe, une traction refroidit (effet Kelvin).
    /// - **Dissipation** : le travail de l'amortissement de Rayleigh `C = α M + β K`
    ///   sur le pas, `wᵀ C w / h` avec `w = h v₁` (Euler implicite) ou
    ///   `h (v₀ + v₁)/2` (trapèzes), `K` à la rotation du milieu du pas.
    ///
    /// La dissipation numérique d'Euler implicite n'est pas comptée : ce n'est pas
    /// de la chaleur. La température est celle du début du pas (découpage
    /// isotherme, conditionnellement stable : Armero et Simo 1992), ce qui suppose
    /// un couplage faible, comme dans les métaux.
    pub fn mechanical_heat(
        &self,
        before: &State,
        after: &State,
        temperatures: &[f64],
        reference: f64,
        time_step: f64,
        scheme: Scheme,
    ) -> Result<Vec<f64>, DeformableError> {
        if self.quadratic.is_some() {
            return Err(DeformableError::InvalidInput(
                "chaleur de la déformation : tétraèdres linéaires seulement",
            ));
        }
        let thermal = self.thermal_properties()?;
        self.check_temperatures(temperatures)?;
        self.check(&before.positions)?;
        self.check(&after.positions)?;
        let n = self.mesh.rest.len();
        if before.velocities.len() != n
            || after.velocities.len() != n
            || !before
                .velocities
                .iter()
                .chain(&after.velocities)
                .all(|v| v.is_finite())
        {
            return Err(DeformableError::InvalidInput(
                "vitesses : une par sommet, valeurs finies",
            ));
        }
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(DeformableError::InvalidInput(
                "le pas de temps doit être fini et strictement positif",
            ));
        }
        if !(reference.is_finite() && reference > 0.0) {
            return Err(DeformableError::InvalidInput(
                "température de référence finie et strictement positive (K)",
            ));
        }
        let h = time_step;
        let w: Vec<DVec3> = match scheme {
            Scheme::BackwardEuler => after.velocities.iter().map(|v| *v * h).collect(),
            Scheme::Trapezoidal => before
                .velocities
                .iter()
                .zip(&after.velocities)
                .map(|(a, b)| (*a + *b) * (0.5 * h))
                .collect(),
        };
        let (alpha, beta) = self.damping;
        let (mu, lambda) = (self.material.mu(), self.material.lambda());
        let material = &self.material;
        let parts = self.compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let mean = e.nodes.iter().map(|&k| temperatures[k]).sum::<f64>() / 4.0;
            let f0 = element::gradient(e, &before.positions);
            let f1 = element::gradient(e, &after.positions);
            let (g, dg, r) = element::stress_and_stretch_rate(e, (f0 + f1) * 0.5, mu, lambda)
                .ok_or(DeformableError::InvertedElement(i))?;
            // Dérivées en température par différence centrée : exactes pour `α`
            // constant, pente moyenne de part et d'autre d'un coude de courbe.
            let delta = 1e-3;
            let stretch_rate = (thermal.thermal_strain(mean + delta, reference)
                - thermal.thermal_strain(mean - delta, reference))
                / (2.0 * delta);
            let modulus_rate = (material.young_factor_at(mean + delta)
                - material.young_factor_at(mean - delta))
                / (2.0 * delta);
            let rate = g * modulus_rate + dg * (e.modulus * stretch_rate);
            let mut energy = mean * e.volume * element::contract(rate, f1 - f0);
            if beta != 0.0 {
                let [a, b, c, d] = e.nodes;
                energy +=
                    beta * element::quadratic(e, &r, mu, lambda, [w[a], w[b], w[c], w[d]]) / h;
            }
            Ok([energy / (4.0 * h); 4])
        });
        let parts: Vec<[f64; 4]> = parts.into_iter().collect::<Result<_, DeformableError>>()?;
        let mut heat = vec![0.0; n];
        self.incidence.gather(&self.compute, &parts, &mut heat);
        if alpha != 0.0 {
            for ((q, m), wi) in heat.iter_mut().zip(&self.masses).zip(&w) {
                *q += alpha * m * wi.length_squared() / (h * h);
            }
        }
        Ok(heat)
    }

    /// Pas thermique **avec rappel de la dilatation** : conduit la chaleur
    /// ([`Self::conduct_heat`]) puis met à jour dilatation et module de chaque élément
    /// ([`Self::set_temperatures`]) aux nouvelles températures, sans que l'appelant
    /// ait à y penser. Les pas mécaniques qui suivent voient la température actuelle.
    ///
    /// La masse reste celle du maillage au repos : elle se conserve quand le solide se
    /// dilate, donc `ρ(T) = ρ₀ / s³` en découle sans modèle de plus. Une erreur laisse
    /// `temperatures` et le solide inchangés.
    pub fn heat_step(
        &mut self,
        temperatures: &mut [f64],
        reference: f64,
        heat: &[f64],
        fixed: &[(usize, f64)],
        time_step: f64,
    ) -> Result<(), DeformableError> {
        let before = temperatures.to_vec();
        self.conduct_heat(temperatures, heat, fixed, time_step)?;
        if let Err(error) = self.set_temperatures(temperatures, reference) {
            temperatures.copy_from_slice(&before);
            return Err(error);
        }
        Ok(())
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
        let masses = &self.masses;
        let old = temperatures.to_vec();
        // Itéré de départ : températures actuelles, sommets imposés à leur valeur.
        let mut x = old.clone();
        for (i, p) in pinned.iter().enumerate() {
            if let Some(v) = p {
                x[i] = *v;
            }
        }
        // Propriétés constantes : un seul Newton (le système est linéaire).
        let rounds = if thermal.varies_in_conduction() {
            30
        } else {
            1
        };
        let mut converged = true;
        let mut converged_outer = false;
        for _ in 0..rounds {
            // Conductivité de chaque élément à sa température moyenne.
            let conductivities: Vec<f64> = self
                .elements
                .iter()
                .map(|e| {
                    let mean = e.nodes.iter().map(|&n| x[n]).sum::<f64>() / 4.0;
                    thermal.conductivity_at(mean)
                })
                .collect();
            let k = |i: usize| conductivities[i];
            // Capacité tangente `m c(T) / Δt`.
            let shift: Vec<f64> = (0..n)
                .map(|i| masses[i] * thermal.specific_heat_at(x[i]) / time_step)
                .collect();
            let mut applied = vec![0.0; n];
            self.conduct(&k, &x, &mut applied);
            // Résidu `m [h(T) − h(T₀)] / Δt + K T − q`, au signe près.
            let mut rhs: Vec<f64> = (0..n)
                .map(|i| {
                    -(masses[i] * thermal.enthalpy_change(old[i], x[i]) / time_step + applied[i]
                        - heat[i])
                })
                .collect();
            for (r, p) in rhs.iter_mut().zip(&pinned) {
                if p.is_some() {
                    *r = 0.0;
                }
            }
            // `(S + K_T) δ = rhs` sur les libres.
            let operator = |v: &[f64], out: &mut [f64]| {
                self.conduct(&k, v, out);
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
            converged = rr <= stop;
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
                break;
            }
            for i in 0..n {
                x[i] += delta[i];
            }
            let biggest = x.iter().cloned().fold(0.0, f64::max);
            let change = delta.iter().map(|d| d.abs()).fold(0.0, f64::max);
            if change <= 1e-12 * biggest {
                converged_outer = true;
                break;
            }
        }
        if rounds > 1 && converged && !converged_outer {
            return Err(DeformableError::NotConverged("conduction non linéaire"));
        }
        if !converged {
            return Err(DeformableError::NotConverged("conduction"));
        }
        if x.iter().any(|t| !(t.is_finite() && *t > 0.0)) {
            return Err(DeformableError::NotConverged(
                "conduction : température non physique",
            ));
        }
        temperatures.copy_from_slice(&x);
        Ok(())
    }
}
