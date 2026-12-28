//! Liquide versé dans un bassin, et second liquide plus léger qui flotte sur le premier.
//! Voir `.agents/knowledge/physics/fluid-dynamics/two-liquids.md`.

use engine_core::DVec3;

use crate::{
    FluidError,
    interface::NEGLIGIBLE,
    melt::share_of,
    surface::{FreeSurfaceFlow, State},
};

/// Part de la boîte au-delà de laquelle elle refuse le liquide versé.
const BRIM: f64 = 0.95;

/// Liquide plus léger mêlé au premier.
#[derive(Debug, Clone)]
pub(crate) struct Light {
    /// Part du liquide de chaque maille qui est du léger.
    pub(crate) share: Vec<f64>,
    /// Allègement du liquide pur, en part de son poids.
    lift: f64,
    /// Vitesse de montée des gouttes, en m/s.
    rise: f64,
    /// Volume à conserver, en mailles.
    due: f64,
}

impl Light {
    /// Allègement de chaque maille, en part de son poids.
    pub(crate) fn lightness(&self) -> Vec<f64> {
        self.share.iter().map(|s| self.lift * s).collect()
    }
}

impl FreeSurfaceFlow {
    /// Ajoute un second liquide, de masse volumique `density` (kg/m³) plus faible, qui prend
    /// la part `share(x)` du liquide présent. Il flotte, et ses gouttes mêlées au premier
    /// remontent à la vitesse `rise` (m/s).
    ///
    /// L'écart de masse volumique ne compte que dans le poids (Boussinesq) : il doit rester
    /// petit. Incompatible avec [`Self::with_heat`].
    pub fn with_light_liquid(
        mut self,
        density: f64,
        rise: f64,
        share: impl Fn(DVec3) -> f64,
    ) -> Result<Self, FluidError> {
        if !(density.is_finite() && density > 0.0 && density < self.density) {
            return Err(FluidError::InvalidInput(
                "second liquide plus léger que le premier",
            ));
        }
        if !(rise.is_finite() && rise >= 0.0) {
            return Err(FluidError::InvalidInput("vitesse de montée positive"));
        }
        if self.state.warmth.is_some() {
            return Err(FluidError::InvalidInput(
                "second liquide ou chaleur, pas les deux",
            ));
        }
        let share: Vec<f64> = (0..self.grid.len())
            .map(|i| share(self.grid.cell_center(i)))
            .collect();
        if !share.iter().all(|s| (0.0..=1.0).contains(s)) {
            return Err(FluidError::InvalidInput("une part entre 0 et 1"));
        }
        let mut light = Light {
            share,
            lift: 1.0 - density / self.density,
            rise,
            due: 0.0,
        };
        light.due = held(&self.state, &light.share);
        self.state.light = Some(light);
        Ok(self)
    }

    /// Part du liquide de chaque maille qui est du léger ; `None` s'il n'y en a pas. Sans
    /// signification loin du liquide.
    pub fn light_share(&self) -> Option<&[f64]> {
        Some(&self.state.light.as_ref()?.share)
    }

    /// Volume du liquide léger, en m³.
    pub fn light_volume(&self) -> f64 {
        (self.state.light.as_ref()).map_or(0.0, |light| light.due * self.grid.cell_volume())
    }

    /// Verse au point `x`, ou au-dessus si la place manque, `volume` (m³) du premier liquide,
    /// de vitesse `velocity` (m/s) et de température `temperature` (K), sans effet si le
    /// liquide n'a pas de chaleur. Rend le volume entré : moins si la colonne est pleine, et
    /// rien si la boîte l'est presque ou si `x` est dehors.
    pub fn add_liquid(
        &mut self,
        x: DVec3,
        volume: f64,
        velocity: DVec3,
        temperature: f64,
    ) -> Result<f64, FluidError> {
        let positive = volume.is_finite() && volume >= 0.0 && temperature > 0.0;
        if !(positive && x.is_finite() && velocity.is_finite() && temperature.is_finite()) {
            return Err(FluidError::InvalidInput(
                "liquide versé : volume positif, valeurs finies",
            ));
        }
        let cell = self.grid.cell_volume();
        let brim = BRIM * cell * self.grid.len() as f64;
        let mut left = volume.min(brim - self.volume());
        let Some(mut i) = self.cell_at(x).filter(|_| left > 0.0) else {
            return Ok(0.0);
        };
        let asked = left;
        let full = self.density * cell;
        let (up, sense) = self.upward();
        loop {
            let open = share_of(&self.state.open, i);
            let state = &mut self.state;
            // Le transport compte sur une maille sans pression au plus à moitié pleine.
            let most = if state.pressurized[i] { 1.0 } else { 0.5 };
            let before = state.fraction[i];
            let added = (most - before).min(left / (cell * open));
            if open > 0.5 && added > 0.0 {
                let after = before + added;
                state.fraction[i] = after;
                if let Some(due) = &mut state.volume {
                    *due += added * open;
                }
                if let Some(light) = &mut state.light {
                    light.share[i] *= before / after;
                }
                if let Some(warmth) = &mut state.warmth {
                    let energy = warmth.heat.melting.energy(temperature);
                    warmth.energy[i] = (before * warmth.energy[i] + added * energy) / after;
                    warmth.due = warmth.due.map(|due| due + added * open * full * energy);
                }
                // Son élan se partage avec le liquide des mailles que chaque face sépare.
                for a in (0..3).filter(|&a| !self.grid.is_invariant(a)) {
                    let sides = [
                        self.grid.neighbor(i, a, false).map(|j| (i, j)),
                        self.grid.neighbor(i, a, true).map(|j| (j, j)),
                    ];
                    for (face, beside) in sides.into_iter().flatten() {
                        let share = added / (after + state.fraction[beside]);
                        let u = &mut state.velocity[a][face];
                        *u += share * (velocity[a] - *u);
                    }
                }
                // Le débit change d'un coup : le pas suivant ne se déduit plus du dernier.
                state.disturbed = true;
                left -= added * open * cell;
            }
            match self.grid.neighbor(i, up, sense > 0.0) {
                Some(above) if left > 1e-12 * asked => i = above,
                _ => return Ok(asked - left.max(0.0)),
            }
        }
    }

    /// Prend de la chaleur au liquide de la surface sous le point `x` : au plus `heat` (J), et
    /// sans le refroidir sous `floor` (K). Rend la chaleur prise.
    pub fn draw_heat(&mut self, x: DVec3, heat: f64, floor: f64) -> f64 {
        let (up, sense) = self.upward();
        let mut found = self.cell_at(x);
        while let Some(i) = found.filter(|&i| self.state.fraction[i] <= 0.5) {
            found = self.grid.neighbor(i, up, sense < 0.0);
        }
        let (Some(i), state) = (found, &mut self.state) else {
            return 0.0;
        };
        let Some(warmth) = &mut state.warmth else {
            return 0.0;
        };
        let mass =
            self.density * self.grid.cell_volume() * state.fraction[i] * share_of(&state.open, i);
        let spare = mass * (warmth.energy[i] - warmth.heat.melting.energy(floor));
        let taken = heat.min(spare).max(0.0);
        warmth.energy[i] -= taken / mass;
        warmth.due = warmth.due.map(|due| due - taken);
        taken
    }

    fn cell_at(&self, x: DVec3) -> Option<usize> {
        let (h, inside) = (self.grid.spacing(), x.cmpge(DVec3::ZERO).all());
        let cell = std::array::from_fn(|a| (x[a] / h[a]) as usize);
        self.grid.index(cell).filter(|_| inside)
    }

    /// Rend au liquide léger le volume que le bord des corps lui a pris ou donné, là où les
    /// deux sont mêlés.
    pub(crate) fn balance_light(&self, state: &mut State) {
        let Some(mut light) = state.light.take() else {
            return;
        };
        let missing = light.due - held(state, &light.share);
        let room: f64 = (0..light.share.len())
            .map(|i| {
                let s = light.share[i];
                state.fraction[i] * share_of(&state.open, i) * s * (1.0 - s)
            })
            .sum();
        if room > 0.0 {
            // Au plus 1 : la part reste entre 0 et 1.
            let push = (missing / room).clamp(-1.0, 1.0);
            for s in &mut light.share {
                *s += push * *s * (1.0 - *s);
            }
        }
        state.light = Some(light);
    }

    /// Sépare les deux liquides pendant `dt` : le léger monte, l'autre prend sa place.
    pub(crate) fn separate(&self, state: &mut State, dt: f64) {
        let Some(light) = &mut state.light else {
            return;
        };
        for s in &mut light.share {
            *s = s.clamp(0.0, 1.0);
        }
        let (up, sense) = self.upward();
        // Au plus une maille par pas.
        let part = (light.rise * dt / self.grid.spacing[up]).min(1.0);
        let content = |i: usize| state.fraction[i] * share_of(&state.open, i);
        let swaps: Vec<(usize, usize, f64)> = (0..light.share.len())
            .filter_map(|i| {
                let above = self.grid.neighbor(i, up, sense > 0.0)?;
                let mixed = light.share[i] * (1.0 - light.share[above]);
                let moved = part * content(i).min(content(above)) * mixed;
                (state.fraction[i] > 0.5 && moved > 0.0).then_some((i, above, moved))
            })
            .collect();
        for (i, above, moved) in swaps {
            if content(above) > NEGLIGIBLE {
                light.share[i] -= moved / content(i);
                light.share[above] += moved / content(above);
            }
        }
    }
}

/// Volume du liquide léger, en mailles.
fn held(state: &State, share: &[f64]) -> f64 {
    (state.fraction.iter().zip(share).enumerate())
        .map(|(i, (c, s))| c * s * share_of(&state.open, i))
        .sum()
}
