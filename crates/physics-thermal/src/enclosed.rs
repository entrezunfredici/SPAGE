//! Gaz enfermé entre des parois qui bougent, chauffent et fuient.

use crate::{GasState, ThermalError, Transformation, gas::positive};

/// Part du débit idéal qui passe par une fente à bords vifs.
const DISCHARGE: f64 = 0.61;
/// Part de la masse qui sort ou entre au plus à chaque sous-pas de la fuite.
const PORTION: f64 = 0.01;

/// Le gaz du dehors : pression (Pa) et température (K).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outside {
    /// En Pa.
    pub pressure: f64,
    /// En K.
    pub temperature: f64,
}

/// Paroi qui échange de la chaleur avec le gaz.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatedWall {
    /// Coefficient d'échange multiplié par l'aire, en W/K.
    pub exchange: f64,
    /// En K.
    pub temperature: f64,
}

/// Gaz parfait enfermé : une seule pression et une seule température, justes si les parois
/// vont bien moins vite que le son.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnclosedGas {
    state: GasState,
}

impl EnclosedGas {
    /// Gaz à l'équilibre dans l'état donné.
    pub fn new(state: GasState) -> Self {
        Self { state }
    }

    /// État présent.
    pub fn state(&self) -> GasState {
        self.state
    }

    /// Avance de `dt` (s) : le volume devient `volume` (m³) sans échange de chaleur, puis le
    /// gaz échange avec les parois, puis il fuit par `leak` (m²) vers le dehors, ou le dehors
    /// entre. Rend la chaleur prise à chaque paroi, en J.
    pub fn advance(
        &mut self,
        volume: f64,
        dt: f64,
        walls: &[HeatedWall],
        leak: f64,
        outside: Outside,
    ) -> Result<Vec<f64>, ThermalError> {
        positive(&[volume, dt, outside.pressure, outside.temperature])?;
        if !(leak.is_finite() && leak >= 0.0)
            || !(walls.iter()).all(|w| w.exchange >= 0.0 && w.temperature > 0.0)
        {
            return Err(ThermalError::InvalidInput(
                "aire de fuite et échanges positifs, parois plus chaudes que le zéro absolu",
            ));
        }
        let moved = self.state.follow(Transformation::Adiabatic { volume })?;
        let mut state = moved.end();
        // Chaque paroi garde sa température pendant le pas : le gaz tend vers leur moyenne.
        let total: f64 = walls.iter().map(|w| w.exchange).sum();
        let mut heats = vec![0.0; walls.len()];
        if total > 0.0 {
            let mean = walls
                .iter()
                .map(|w| w.exchange * w.temperature)
                .sum::<f64>()
                / total;
            let capacity = state.mass() * state.gas().capacity_at_volume();
            let left = (-total * dt / capacity).exp();
            let gap = state.temperature() - mean;
            // Intégrale de l'écart à la moyenne pendant le pas.
            let lasted = gap * (1.0 - left) * capacity / total;
            for (heat, wall) in heats.iter_mut().zip(walls) {
                *heat = wall.exchange * ((wall.temperature - mean) * dt - lasted);
            }
            state = GasState::new(state.gas(), state.mass(), mean + gap * left, volume)?;
        }
        self.state = drain(state, dt, leak, outside)?;
        Ok(heats)
    }
}

/// Débit (kg/s) d'un gaz à `t` (K) par un orifice de `area` (m²), de la pression `up` vers
/// `down` (Pa) : écoulement isentropique jusqu'au col.
pub(crate) fn orifice(area: f64, [up, down]: [f64; 2], r: f64, g: f64, t: f64) -> f64 {
    // Au-delà du rapport critique, la vitesse du son au col fixe le débit.
    let critical = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let x = (down / up).max(critical);
    let speed = 2.0 * g / (g - 1.0) * (x.powf(2.0 / g) - x.powf((g + 1.0) / g));
    DISCHARGE * area * up * (speed.max(0.0) / (r * t)).sqrt()
}

/// Fuite d'un réservoir par un orifice, écoulement isentropique jusqu'au col.
fn drain(
    mut state: GasState,
    mut dt: f64,
    leak: f64,
    outside: Outside,
) -> Result<GasState, ThermalError> {
    let gas = state.gas();
    let (r, g) = (gas.constant(), gas.gamma());
    while leak > 0.0 && dt > 0.0 {
        let (inside, there) = (state.pressure(), outside.pressure);
        let leaving = inside > there;
        let (up, down, t) = if leaving {
            (inside, there, state.temperature())
        } else {
            (there, inside, outside.temperature)
        };
        let rate = orifice(leak, [up, down], r, g, t);
        // Jamais au-delà de l'égalité des pressions.
        let level = (up - down) * state.volume() / (g * r * t);
        let most = (PORTION * state.mass()).min(level);
        if rate <= 0.0 || most <= 1e-12 * state.mass() {
            break;
        }
        let moved = (rate * dt).min(most);
        // Le gaz qui passe emporte son enthalpie.
        let sign = if leaving { -1.0 } else { 1.0 };
        let mass = state.mass() + sign * moved;
        let energy = state.energy() + sign * moved * gas.capacity_at_pressure() * t;
        state = GasState::new(
            gas,
            mass,
            energy / (mass * gas.capacity_at_volume()),
            state.volume(),
        )?;
        dt -= moved / rate;
        if moved == level {
            break;
        }
    }
    Ok(state)
}
