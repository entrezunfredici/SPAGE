//! Eau, vapeur et air enfermés ensemble, à l'équilibre. Voir
//! `.agents/knowledge/physics/thermodynamics/enclosed-gas.md`.

use crate::{
    HeatedWall, Outside, Substance, ThermalError, curves::GAS_CONSTANT, enclosed::orifice,
    gas::positive,
};

/// Eau liquide : masse volumique (kg/m³) et chaleur massique (J/(kg·K)), constantes.
const DENSITY: f64 = 998.0;
const LIQUID: f64 = 4190.0;
/// Chaleur massique de la vapeur à pression constante, en J/(kg·K).
const VAPOR: f64 = 1900.0;
/// Origine de l'énergie du liquide, en K.
const ORIGIN: f64 = 273.15;
/// Température (K) où la chaleur d'ébullition est lue ; elle varie ensuite de
/// `VAPOR − LIQUID` par kelvin (loi de Kirchhoff).
const BOILS: f64 = 373.15;
/// Températures (K) entre lesquelles l'état est cherché.
const RANGE: [f64; 2] = [150.0, 4000.0];
/// Part du gaz qui passe au plus à chaque sous-pas de la fuite, et nombre de sous-pas.
const PORTION: f64 = 0.02;
const PASSES: usize = 100;

/// Air sec et eau dans un volume fermé, à une seule température. La vapeur est à la pression
/// d'équilibre tant qu'il reste du liquide.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteamVessel {
    water: Substance,
    /// Chaleur d'ébullition à [`BOILS`], en J/kg.
    latent: f64,
    /// Masses d'air et d'eau, en kg.
    air: f64,
    mass: f64,
    /// En J.
    energy: f64,
    volume: f64,
    now: Mix,
}

/// État à l'équilibre.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Mix {
    temperature: f64,
    /// En kg.
    vapor: f64,
    /// Volume laissé au gaz, en m³.
    room: f64,
    pressure: f64,
}

fn air_constant() -> f64 {
    crate::IdealGas::air().constant()
}

impl SteamVessel {
    /// `water` (kg) d'eau dans `volume` (m³), sous de l'air humide à `pressure` (Pa) et
    /// `temperature` (K) en tout.
    pub fn new(
        water: f64,
        volume: f64,
        pressure: f64,
        temperature: f64,
    ) -> Result<Self, ThermalError> {
        positive(&[water, volume, pressure, temperature])?;
        let substance = Substance::water();
        let mut vessel = Self {
            water: substance,
            latent: substance.vaporization_heat(BOILS),
            air: 0.0,
            mass: water,
            energy: 0.0,
            volume,
            now: Mix {
                temperature,
                vapor: 0.0,
                room: volume,
                pressure,
            },
        };
        vessel.fits(volume)?;
        let mix = vessel.at(temperature, volume);
        let dry = pressure - vessel.saturation(temperature);
        vessel.air = (dry * mix.room / (air_constant() * temperature)).max(0.0);
        vessel.now = vessel.at(temperature, volume);
        vessel.energy = vessel.energy_of(&vessel.now);
        Ok(vessel)
    }

    /// Contenu d'un volume d'air sec, encore sans eau.
    pub fn around(air: crate::GasState) -> Result<Self, ThermalError> {
        let mut vessel = Self::new(1e-9, air.volume(), air.pressure(), air.temperature())?;
        (vessel.air, vessel.mass) = (air.mass(), 0.0);
        vessel.now = vessel.at(air.temperature(), air.volume());
        vessel.energy = vessel.energy_of(&vessel.now);
        Ok(vessel)
    }

    /// Ajoute `water` (kg) de liquide à `temperature` (K).
    pub fn pour(&mut self, water: f64, temperature: f64) -> Result<(), ThermalError> {
        positive(&[water, temperature])?;
        self.mass += water;
        if let Err(error) = self.fits(self.volume) {
            self.mass -= water;
            return Err(error);
        }
        self.energy += water * LIQUID * (temperature - ORIGIN);
        self.now = self.settle(self.energy, self.volume)?;
        Ok(())
    }

    fn fits(&self, volume: f64) -> Result<(), ThermalError> {
        if volume.is_finite() && volume > self.mass / DENSITY {
            Ok(())
        } else {
            Err(ThermalError::InvalidInput(
                "volume plus grand que celui de l'eau liquide",
            ))
        }
    }

    fn vapor_constant(&self) -> f64 {
        GAS_CONSTANT / self.water.molar_mass()
    }

    /// Pression d'équilibre de la vapeur (Pa) ; prolongée au-delà du point critique.
    fn saturation(&self, t: f64) -> f64 {
        /// Fin de la courbe suivie, en K, et sa pente `−d ln p / d(1/T)`.
        const END: f64 = 640.0;
        const SLOPE: f64 = 4700.0;
        let curve = |t: f64| self.water.vapor_pressure(t).unwrap_or(0.0);
        if t < END {
            curve(t)
        } else {
            curve(END) * (SLOPE * (1.0 / END - 1.0 / t)).exp()
        }
    }

    fn latent_at(&self, t: f64) -> f64 {
        self.latent + (VAPOR - LIQUID) * (t - BOILS)
    }

    /// Partage de l'eau entre liquide et vapeur à `t`.
    fn at(&self, t: f64, volume: f64) -> Mix {
        let r = self.vapor_constant();
        // Masse de vapeur par m³ de gaz ; le liquide disparu lui laisse sa place.
        let dense = self.saturation(t) / (r * t);
        let room = (volume - self.mass / DENSITY) / (1.0 - (dense / DENSITY).min(0.9));
        let (vapor, room) = if dense * room >= self.mass {
            (self.mass, volume)
        } else {
            (dense * room, room)
        };
        Mix {
            temperature: t,
            vapor,
            room,
            pressure: (self.air * air_constant() + vapor * r) * t / room,
        }
    }

    fn energy_of(&self, mix: &Mix) -> f64 {
        let t = mix.temperature;
        self.air * crate::IdealGas::air().capacity_at_volume() * t
            + self.mass * LIQUID * (t - ORIGIN)
            + mix.vapor * (self.latent_at(t) - self.vapor_constant() * t)
    }

    /// Température où l'énergie du contenu est `energy` (J), près de celle d'avant.
    fn settle(&self, energy: f64, volume: f64) -> Result<Mix, ThermalError> {
        let excess = |t: f64| self.energy_of(&self.at(t, volume)) - energy;
        let start = self.now.temperature;
        let mut reach = 0.01;
        let [mut low, mut high] = [start; 2];
        while excess(low) > 0.0 || excess(high) < 0.0 {
            if low <= RANGE[0] && high >= RANGE[1] {
                return Err(ThermalError::OutOfRange);
            }
            low = (start - reach).max(RANGE[0]);
            high = (start + reach).min(RANGE[1]);
            reach *= 4.0;
        }
        // Cordes bornées (Illinois).
        let (mut under, mut over) = (excess(low), excess(high));
        let mut t = start;
        for _ in 0..60 {
            if high - low <= 1e-12 * start || over == under {
                break;
            }
            t = (low * over - high * under) / (over - under);
            let found = excess(t);
            if found.abs() <= 1e-14 * (energy.abs() + self.mass * LIQUID) {
                break;
            }
            if found > 0.0 {
                (high, over) = (t, found);
                under *= 0.5;
            } else {
                (low, under) = (t, found);
                over *= 0.5;
            }
        }
        Ok(self.at(t, volume))
    }

    /// En K.
    pub fn temperature(&self) -> f64 {
        self.now.temperature
    }

    /// Pression totale, en Pa.
    pub fn pressure(&self) -> f64 {
        self.now.pressure
    }

    /// Volume en tout, en m³.
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// Énergie interne, en J : liquide à 0 °C et air au zéro absolu comptés pour zéro.
    pub fn energy(&self) -> f64 {
        self.energy
    }

    /// Masses d'air, de vapeur et de liquide, en kg.
    pub fn masses(&self) -> [f64; 3] {
        [self.air, self.now.vapor, self.mass - self.now.vapor]
    }

    /// Volume du liquide, en m³.
    pub fn liquid_volume(&self) -> f64 {
        (self.mass - self.now.vapor) / DENSITY
    }

    /// Retire `mass` (kg) de liquide, au plus tout ce qu'il y a. Rend ce qui est sorti.
    pub fn tap(&mut self, mass: f64) -> Result<f64, ThermalError> {
        let [.., liquid] = self.masses();
        let taken = mass.clamp(0.0, liquid);
        if taken > 0.0 {
            self.mass -= taken;
            self.energy -= taken * LIQUID * (self.now.temperature - ORIGIN);
            self.now = self.settle(self.energy, self.volume)?;
        }
        Ok(taken)
    }

    /// Gaz qui passe entre deux volumes par une ouverture de `area` (m²) pendant `dt` (s), du
    /// plus au moins comprimé : écoulement isentropique jusqu'au col, comme pour une fuite.
    /// Masse et énergie passent de l'un à l'autre sans perte.
    pub fn exchange(
        &mut self,
        other: &mut Self,
        area: f64,
        mut dt: f64,
    ) -> Result<(), ThermalError> {
        positive(&[area, dt])?;
        for _ in 0..PASSES {
            let (from, to) = if self.now.pressure > other.now.pressure {
                (&mut *self, &mut *other)
            } else {
                (&mut *other, &mut *self)
            };
            let gas = from.air + from.now.vapor;
            if gas <= 0.0 || dt <= 0.0 {
                break;
            }
            let (r, cp, t) = from.mixture();
            let gamma = cp / (cp - r);
            let [up, down] = [from.now.pressure, to.now.pressure];
            let rate = orifice(area, [up, down], r, gamma, t);
            // Jamais au-delà de l'égalité des pressions.
            let level = (up - down) / (gamma * r * t * (1.0 / from.now.room + 1.0 / to.now.room));
            let most = (PORTION * gas).min(level);
            if rate <= 0.0 || most <= 1e-9 * gas {
                break;
            }
            let moved = (rate * dt).min(most);
            let [air, steam, energy] = from.release(moved / gas);
            to.air += air;
            to.mass += steam;
            to.energy += energy;
            from.now = from.settle(from.energy, from.volume)?;
            to.now = to.settle(to.energy, to.volume)?;
            dt -= moved / rate;
        }
        Ok(())
    }

    /// Réunit deux contenus dans la somme de leurs volumes, sans échange avec le dehors.
    pub fn join(&self, other: &Self) -> Result<Self, ThermalError> {
        let mut all = *self;
        all.air += other.air;
        all.mass += other.mass;
        all.volume += other.volume;
        all.energy += other.energy;
        all.now = all.settle(all.energy, all.volume)?;
        Ok(all)
    }

    /// Coupe le contenu en deux, à la même température : la seconde part a `volume` (m³), et
    /// `liquid` (m³ de liquide). Le gaz se partage selon la place qui lui reste.
    pub fn split(&self, volume: f64, liquid: f64) -> Result<[Self; 2], ThermalError> {
        let liquid = liquid.clamp(0.0, self.liquid_volume());
        let room = volume - liquid;
        if !(room > 0.0 && room < self.now.room) {
            return Err(ThermalError::InvalidInput("part plus petite que le tout"));
        }
        let share = room / self.now.room;
        let part = |share: f64, liquid: f64, volume: f64| {
            let mut part = *self;
            part.air *= share;
            part.mass = share * self.now.vapor + DENSITY * liquid;
            part.volume = volume;
            part.now = part.at(self.now.temperature, volume);
            part.energy = part.energy_of(&part.now);
            part
        };
        Ok([
            part(
                1.0 - share,
                self.liquid_volume() - liquid,
                self.volume - volume,
            ),
            part(share, liquid, volume),
        ])
    }

    /// Constante (J/(kg·K)), chaleur massique à pression constante et température du gaz.
    fn mixture(&self) -> (f64, f64, f64) {
        let dry = crate::IdealGas::air();
        let (air, vapor) = (self.air, self.now.vapor);
        let gas = air + vapor;
        (
            (air * dry.constant() + vapor * self.vapor_constant()) / gas,
            (air * dry.capacity_at_pressure() + vapor * VAPOR) / gas,
            self.now.temperature,
        )
    }

    /// Enlève la part `share` du gaz, avec son enthalpie. Rend l'air et la vapeur (kg) et
    /// l'énergie (J) partis ; l'état est à remettre à l'équilibre.
    fn release(&mut self, share: f64) -> [f64; 3] {
        let t = self.now.temperature;
        let (air, steam) = (share * self.air, share * self.now.vapor);
        let energy = air * crate::IdealGas::air().capacity_at_pressure() * t
            + steam * (LIQUID * (t - ORIGIN) + self.latent_at(t));
        self.air -= air;
        self.mass -= steam;
        self.energy -= energy;
        [air, steam, energy]
    }

    /// Échange (W/(m²·K)) entre le gaz et une paroi plus froide où sa vapeur se condense, à
    /// ajouter à celui de l'air : corrélation de Tagami, `50 x` BTU/(h·ft²·°F) avec `x` la
    /// masse de vapeur par masse d'air. À borner : elle croît sans limite sans air.
    pub fn condensation(&self) -> f64 {
        const TAGAMI: f64 = 50.0 * 5.678;
        TAGAMI * self.now.vapor / self.air.max(1e-12)
    }

    /// Le volume devient `volume` sans échange de chaleur.
    fn stretch(&mut self, volume: f64) -> Result<(), ThermalError> {
        // Travail à la pression moyenne du pas.
        let swept = volume - self.volume;
        let mut mix = self.now;
        for _ in 0..4 {
            let mean = 0.5 * (self.now.pressure + mix.pressure);
            mix = self.settle(self.energy - mean * swept, volume)?;
        }
        (self.now, self.volume) = (mix, volume);
        self.energy = self.energy_of(&mix);
        Ok(())
    }

    /// Détente réversible sans chaleur jusqu'à la pression `outside` (Pa) : travail de tout
    /// le contenu, en J, et contenu au bout. Un liquide plus chaud que 100 °C s'y vaporise
    /// en partie.
    pub fn expansion(&self, outside: f64) -> Result<(f64, Self), ThermalError> {
        /// Croissance du gaz à chaque pas, et nombre de pas au plus.
        const GROWTH: f64 = 0.02;
        const MOST: usize = 2000;
        positive(&[outside])?;
        let mut end = *self;
        for _ in 0..MOST {
            if end.now.pressure <= outside {
                break;
            }
            let before = end;
            end.stretch(end.volume + GROWTH * end.now.room)?;
            if end.now.pressure < outside {
                // Dernier pas : juste à la pression du dehors.
                let share =
                    (before.now.pressure - outside) / (before.now.pressure - end.now.pressure);
                let volume = before.volume + share * GROWTH * before.now.room;
                end = before;
                end.stretch(volume)?;
                break;
            }
        }
        Ok((self.energy - end.energy, end))
    }

    /// Si le volume s'ouvre d'un coup : énergie (J) que l'eau surchauffée ajoute au souffle du
    /// gaz, et liquide (kg) qui reste. C'est un maximum : la détente est supposée réversible.
    pub fn flash(&self, outside: f64) -> Result<(f64, f64), ThermalError> {
        let net = |vessel: &Self| -> Result<(f64, Self), ThermalError> {
            let (work, end) = vessel.expansion(outside)?;
            Ok((work - outside * (end.volume - vessel.volume), end))
        };
        let (all, end) = net(self)?;
        let mut gas = *self;
        gas.mass = self.now.vapor;
        gas.volume = self.now.room;
        gas.now = gas.at(self.now.temperature, gas.volume);
        gas.energy = gas.energy_of(&gas.now);
        Ok(((all - net(&gas)?.0).max(0.0), end.masses()[2]))
    }

    /// Vrai si le liquide bout dehors : sa vapeur dépasse la pression `outside` (Pa).
    pub fn boils(&self, outside: f64) -> bool {
        self.mass > self.now.vapor && self.saturation(self.now.temperature) >= outside
    }

    /// Avance de `dt` (s), comme [`crate::EnclosedGas::advance`]. Le gaz qui fuit est un
    /// mélange d'air et de vapeur ; le liquide reste.
    pub fn advance(
        &mut self,
        volume: f64,
        dt: f64,
        walls: &[HeatedWall],
        leak: f64,
        outside: Outside,
    ) -> Result<Vec<f64>, ThermalError> {
        positive(&[volume, dt, outside.pressure, outside.temperature])?;
        self.fits(volume)?;
        if !(leak.is_finite() && leak >= 0.0)
            || !(walls.iter()).all(|w| w.exchange >= 0.0 && w.temperature > 0.0)
        {
            return Err(ThermalError::InvalidInput(
                "aire de fuite et échanges positifs, parois plus chaudes que le zéro absolu",
            ));
        }
        if volume != self.volume {
            self.stretch(volume)?;
        }
        let total: f64 = walls.iter().map(|w| w.exchange).sum();
        let mut heats = vec![0.0; walls.len()];
        if total > 0.0 {
            let pull: f64 = walls.iter().map(|w| w.exchange * w.temperature).sum();
            let mean = pull / total;
            let t = self.now.temperature;
            // Chaleur pour 1 K, ébullition comprise.
            let nudge = 0.01;
            let capacity =
                (self.energy_of(&self.at(t + nudge, volume)) - self.energy_of(&self.now)) / nudge;
            let lasted = (t - mean) * -(-total * dt / capacity).exp_m1() * capacity / total;
            for (heat, wall) in heats.iter_mut().zip(walls) {
                *heat = wall.exchange * ((wall.temperature - mean) * dt - lasted);
            }
            self.energy += heats.iter().sum::<f64>();
            self.now = self.settle(self.energy, volume)?;
        }
        self.drain(dt, leak, outside)?;
        Ok(heats)
    }

    fn drain(&mut self, mut dt: f64, leak: f64, outside: Outside) -> Result<(), ThermalError> {
        let dry = crate::IdealGas::air();
        for _ in 0..PASSES {
            if leak <= 0.0 || dt <= 0.0 {
                break;
            }
            let pressure = self.now.pressure;
            let gas = self.air + self.now.vapor;
            let leaving = pressure > outside.pressure;
            let (r, cp, t) = if leaving {
                self.mixture()
            } else {
                (
                    dry.constant(),
                    dry.capacity_at_pressure(),
                    outside.temperature,
                )
            };
            let gamma = cp / (cp - r);
            let (up, down) = (
                pressure.max(outside.pressure),
                pressure.min(outside.pressure),
            );
            let rate = orifice(leak, [up, down], r, gamma, t);
            // Jamais au-delà de l'égalité des pressions : l'ébullition la retarde encore.
            let level = (up - down) * self.now.room / (gamma * r * t);
            let most = (PORTION * gas).min(level);
            if rate <= 0.0 || most <= 1e-9 * gas {
                break;
            }
            let moved = (rate * dt).min(most);
            // Le gaz qui passe emporte son enthalpie.
            if leaving {
                self.release(moved / gas);
            } else {
                self.air += moved;
                self.energy += moved * dry.capacity_at_pressure() * t;
            }
            self.now = self.settle(self.energy, self.volume)?;
            dt -= moved / rate;
        }
        Ok(())
    }
}
