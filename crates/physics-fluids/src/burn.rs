//! Feu dans un gaz dilatable : combustible, oxygène et fumée portés par l'écoulement. Voir
//! `.agents/knowledge/physics/chemistry/fire.md`.

use engine_core::{Compute, DVec3};

use crate::{Body, Flow, FluidError, flow::Faces, gas::HEAVY, grid::Links, heat::Warmth};

/// Part de la masse de l'air frais qui est de l'oxygène.
const FRESH_OXYGEN: f64 = 0.232;
/// Masse molaire de l'air par rapport à celle de l'oxygène.
const AIR_TO_OXYGEN: f64 = 28.85 / 32.0;
/// Part de moles d'oxygène sous laquelle une flamme s'éteint dans un gaz froid, et
/// température (K) au-dessus de laquelle elle ne s'éteint plus (modèle « Extinction 1 » de
/// FDS).
const LEAST_OXYGEN: f64 = 0.135;
const FREE_BURN: f64 = 873.15;
/// Température (K) d'une maille qui allume ses voisines. C'est une moyenne sur la maille,
/// bien plus froide que la flamme elle-même.
const LIGHTS: f64 = 500.0;
/// Temps de mélange par les tourbillons (FDS) et énergie de ceux-ci (Deardorff).
const STIRRING: f64 = 0.4;
const EDDY: f64 = 0.1;
/// Constante de Stefan-Boltzmann, en W/(m²·K⁴).
const STEFAN: f64 = 5.670_374e-8;
/// Émissivité des corps.
const EMISSIVITY: f64 = 0.9;

/// Combustion d'un combustible gazeux dans l'air, aussi rapide que le mélange des deux.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Combustion {
    heat: f64,
    oxygen: f64,
    radiated: f64,
    smoke: f64,
}

impl Combustion {
    /// Chaleur dégagée (J) et oxygène consommé (kg) par kilogramme de combustible. Un tiers
    /// de la chaleur est rayonné, et il n'y a pas de fumée.
    pub fn new(heating_value: f64, oxygen: f64) -> Result<Self, FluidError> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        if !(positive(heating_value) && positive(oxygen)) {
            return Err(FluidError::InvalidInput(
                "combustion : chaleur et oxygène strictement positifs",
            ));
        }
        Ok(Self {
            heat: heating_value,
            oxygen,
            radiated: 1.0 / 3.0,
            smoke: 0.0,
        })
    }

    /// Part de la chaleur rayonnée par la flamme, de 0 à 1.
    pub fn with_radiation(mut self, share: f64) -> Result<Self, FluidError> {
        if !(0.0..=1.0).contains(&share) {
            return Err(FluidError::InvalidInput("part rayonnée de 0 à 1"));
        }
        self.radiated = share;
        Ok(self)
    }

    /// Fumée (kg) laissée par kilogramme de combustible brûlé.
    pub fn with_smoke(mut self, share: f64) -> Result<Self, FluidError> {
        if !(0.0..=1.0).contains(&share) {
            return Err(FluidError::InvalidInput("part de fumée de 0 à 1"));
        }
        self.smoke = share;
        Ok(self)
    }
}

/// Combustible, oxygène et fumée, dans cet ordre.
pub(crate) type Gases = [Vec<f64>; 3];
const FUEL: usize = 0;
const OXYGEN: usize = 1;
const SMOKE: usize = 2;

#[derive(Debug, Clone)]
pub(crate) struct Burning {
    law: Combustion,
    /// Masses par unité de volume (kg/m³), et celles de l'étage en cours.
    pub(crate) gases: Gases,
    stage: Gases,
    /// Combustible ajouté, en kg/(m³·s) ; vide : aucun.
    pub(crate) supply: Vec<f64>,
    /// Mailles allumées de l'extérieur.
    spark: Vec<bool>,
    /// Chaleur donnée au gaz pendant le pas, en W/m³.
    pub(crate) power: Vec<f64>,
    /// Chaleur dégagée en tout, rayonnement compris (W), et son centre (m).
    total: f64,
    center: DVec3,
}

impl Burning {
    /// Part de chaque gaz dans l'air frais.
    const FRESH: [f64; 3] = [0.0, FRESH_OXYGEN, 0.0];

    fn new(law: Combustion, density: &[f64]) -> Self {
        let gases: Gases = Self::FRESH.map(|share| density.iter().map(|d| d * share).collect());
        Self {
            law,
            stage: gases.clone(),
            gases,
            supply: Vec::new(),
            spark: Vec::new(),
            power: vec![0.0; density.len()],
            total: 0.0,
            center: DVec3::ZERO,
        }
    }

    /// Brûle pendant `dt` ce que le mélange permet, avec `eddies` la viscosité turbulente
    /// dynamique des mailles (vide sans modèle).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn burn(
        &mut self,
        compute: &Compute,
        grid: &Links,
        warmth: &Warmth,
        density: &[f64],
        eddies: &[f64],
        gravity: f64,
        dt: f64,
    ) {
        let t = &warmth.temperature;
        let size = grid.cell_volume().cbrt();
        let hot = |i: usize| t[i] > LIGHTS || self.spark.get(i).copied().unwrap_or(false);
        let law = self.law;
        let burned = compute.map_from(HEAVY, t.len(), |i| {
            let fuel = self.gases[FUEL][i].max(0.0);
            let oxygen = self.gases[OXYGEN][i].max(0.0);
            let most = fuel.min(oxygen / law.oxygen);
            if most <= 0.0 {
                return 0.0;
            }
            let lit = hot(i)
                || (0..3).any(|a| {
                    [false, true]
                        .into_iter()
                        .any(|high| grid.neighbor(i, a, high).is_some_and(&hot))
                });
            let cold = (FREE_BURN - t[i]) / (FREE_BURN - warmth.heat.reference());
            let share = oxygen / density[i] * AIR_TO_OXYGEN;
            if !lit || share < LEAST_OXYGEN * cold.max(0.0) {
                return 0.0;
            }
            let spread = warmth.conductivity(t[i]) / (density[i] * warmth.heat.capacity());
            let mut slowness = 1.0 / (size * size / spread.max(1e-300));
            if gravity > 0.0 {
                slowness = slowness.max((0.5 * gravity / size).sqrt());
            }
            if let Some(mu) = eddies.get(i) {
                let speed = mu / density[i] / (EDDY * size);
                slowness = slowness.max((2.0f64 / 3.0).sqrt() * speed / (STIRRING * size));
            }
            most * -(-dt * slowness).exp_m1()
        });
        let volume = grid.cell_volume();
        self.total = 0.0;
        self.center = DVec3::ZERO;
        for (i, &fuel) in burned.iter().enumerate() {
            self.gases[FUEL][i] -= fuel;
            self.gases[OXYGEN][i] -= fuel * law.oxygen;
            self.gases[SMOKE][i] += fuel * law.smoke;
            let released = fuel * law.heat / dt;
            self.power[i] = released * (1.0 - law.radiated);
            self.total += released * volume;
            self.center += released * volume * grid.cell_center(i);
        }
        if self.total > 0.0 {
            self.center /= self.total;
        }
    }

    /// Pas (s) pendant lequel le combustible ajouté et la chaleur du dernier pas n'ajoutent
    /// pas plus d'une demi-maille de gaz, ni une flamme naissante ne brûle d'un coup.
    pub(crate) fn longest_step(
        &self,
        warmth: &Warmth,
        nominal: f64,
        gravity: f64,
        size: f64,
    ) -> f64 {
        let stiffness = warmth.stiffness();
        let growth = (self.power.iter().enumerate())
            .map(|(i, power)| {
                let supply = self.supply.get(i).copied().unwrap_or(0.0);
                stiffness * power / warmth.pressure
                    + supply / warmth.density(warmth.temperature[i], nominal)
            })
            .fold(0.0, f64::max);
        let mixing = 0.25 * (2.0 * size / gravity.max(1e-300)).sqrt();
        mixing.min(0.5 / growth)
    }

    pub(crate) fn start(&mut self) {
        self.stage.clone_from(&self.gases);
    }

    /// Une maille prise par un corps ne contient plus que de l'air frais.
    pub(crate) fn clear(&mut self, i: usize, density: f64) {
        for (gas, share) in self.gases.iter_mut().zip(Self::FRESH) {
            gas[i] = share * density;
        }
    }

    /// Avance les gaz de l'étage de `dt`, puis les mêle à l'état de départ selon `[first,
    /// previous]`. `mix` : conductivité massique `ρ D` entre deux mailles voisines, nulle à
    /// travers un corps. `loss` : divergence de la vitesse, moins ce que sort l'air frais.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn carry(
        &mut self,
        compute: &Compute,
        grid: &Links,
        warmth: &Warmth,
        carrier: &Faces,
        density: &[f64],
        mixing: &Faces,
        loss: impl Fn(usize) -> f64 + Sync,
        dt: f64,
        [first, previous]: [f64; 2],
    ) {
        for (rank, start) in self.gases.iter().enumerate() {
            let old = std::mem::take(&mut self.stage[rank]);
            let share = |i: usize| old[i] / density[i];
            self.stage[rank] = compute.map_from(HEAVY, old.len(), |i| {
                let mut rate = warmth.carry(grid, carrier, &old, |_| None, i) - old[i] * loss(i);
                for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
                    let h = grid.spacing[a];
                    for high in [false, true] {
                        if let Some(j) = grid.neighbor(i, a, high) {
                            let face = if high { j } else { i };
                            rate += mixing[a][face] * (share(j) - share(i)) / (h * h);
                        }
                    }
                }
                if rank == FUEL {
                    rate += self.supply.get(i).copied().unwrap_or(0.0);
                }
                first * start[i] + previous * (old[i] + dt * rate)
            });
        }
    }

    pub(crate) fn finish(&mut self) {
        std::mem::swap(&mut self.gases, &mut self.stage);
        for gas in &mut self.gases {
            for c in gas {
                *c = c.max(0.0);
            }
        }
    }

    /// Remplace une part `1 − kept` du volume de la maille par de l'air frais.
    pub(crate) fn renew(&mut self, i: usize, kept: f64, fresh: f64) {
        for (gas, share) in self.gases.iter_mut().zip(Self::FRESH) {
            gas[i] = kept * gas[i] + (1.0 - kept) * share * fresh;
        }
    }

    pub(crate) fn is_finite(&self) -> bool {
        self.stage.iter().flatten().all(|c| c.is_finite())
    }

    /// Chauffe les corps par le rayonnement de la flamme, vue comme un point, et les
    /// refroidit par le leur, pendant `dt`.
    pub(crate) fn shine(&self, bodies: &mut [Body], room: f64, dt: f64) {
        for body in bodies.iter_mut().filter(|b| b.capacity.is_some()) {
            let area = body.area();
            let far = (body.position - self.center).length().max(body.radius());
            // Une forme convexe montre en moyenne le quart de sa surface.
            let seen = (0.25 * area / (4.0 * std::f64::consts::PI * far * far)).min(0.5);
            let received = EMISSIVITY * seen * self.law.radiated * self.total;
            let lost = EMISSIVITY * STEFAN * area * (body.temperature.powi(4) - room.powi(4));
            body.warm(dt * (received - lost));
        }
    }
}

impl Flow {
    /// Laisse brûler dans l'air un combustible gazeux. Demande un gaz dilatable au transport
    /// borné ([`crate::Heat::as_gas`], [`crate::Heat::bounded`]). Au départ, l'air est frais
    /// et sans combustible. La flamme passe d'une maille à ses voisines si elle est assez
    /// chaude ; la première s'allume avec [`Self::ignite`].
    pub fn with_combustion(mut self, law: Combustion) -> Result<Self, FluidError> {
        if !(self.warmth.as_ref()).is_some_and(|w| w.heat.is_gas() && w.is_bounded()) {
            return Err(FluidError::InvalidInput(
                "feu : gaz dilatable au transport borné",
            ));
        }
        self.burning = Some(Burning::new(law, &self.density()));
        Ok(self)
    }

    /// Ouvre la boîte à l'air libre : dans chaque maille, `rate(x)` (1/s) est la part du gaz
    /// remplacée chaque seconde par de l'air frais, à la température de référence. La
    /// pression reste alors constante, et le gaz en trop sort par ces mailles. Demande un
    /// gaz dilatable, et au moins une maille renouvelée.
    pub fn with_fresh_air(mut self, rate: impl Fn(DVec3) -> f64) -> Result<Self, FluidError> {
        let renewal: Vec<f64> = (0..self.grid.len())
            .map(|i| rate(self.grid.cell_center(i)))
            .collect();
        if !(self.warmth.as_ref()).is_some_and(|w| w.heat.is_gas())
            || renewal.iter().any(|r| !(r.is_finite() && *r >= 0.0))
            || !renewal.iter().any(|r| *r > 0.0)
        {
            return Err(FluidError::InvalidInput(
                "air frais : gaz dilatable, et des taux positifs dont un non nul",
            ));
        }
        self.renewal = renewal;
        Ok(self)
    }

    /// Combustible gazeux ajouté à chaque maille, en kg/(m³·s), jusqu'au prochain appel : une
    /// nappe ou un solide qui s'évapore. Refusé sans [`Self::with_combustion`].
    pub fn set_fuel_supply(&mut self, supply: &[f64]) -> Result<(), FluidError> {
        let n = self.grid.len();
        let burning = (self.burning.as_mut())
            .ok_or(FluidError::InvalidInput("écoulement sans combustion"))?;
        if supply.len() != n || supply.iter().any(|s| !(s.is_finite() && *s >= 0.0)) {
            return Err(FluidError::InvalidInput(
                "un débit positif de combustible par maille",
            ));
        }
        burning.supply = supply.to_vec();
        Ok(())
    }

    /// Allume le combustible des mailles choisies, et le garde allumé jusqu'au prochain
    /// appel. Refusé sans [`Self::with_combustion`].
    pub fn ignite(&mut self, lit: impl Fn(DVec3) -> bool) -> Result<(), FluidError> {
        let grid = self.grid;
        let burning = (self.burning.as_mut())
            .ok_or(FluidError::InvalidInput("écoulement sans combustion"))?;
        burning.spark = (0..grid.len()).map(|i| lit(grid.cell_center(i))).collect();
        Ok(())
    }

    /// Chaleur dégagée par le feu au dernier pas, rayonnement compris (W).
    pub fn heat_release(&self) -> f64 {
        self.burning.as_ref().map_or(0.0, |b| b.total)
    }

    /// Chaleur que le feu a donnée au gaz de chaque maille au dernier pas (W/m³) : là où
    /// elle n'est pas nulle, il y a une flamme.
    pub fn flames(&self) -> Option<&[f64]> {
        self.burning.as_ref().map(|b| &b.power[..])
    }

    fn gas(&self, rank: usize) -> Option<&[f64]> {
        self.burning.as_ref().map(|b| &b.gases[rank][..])
    }

    /// Combustible gazeux, en kg/m³.
    pub fn fuel(&self) -> Option<&[f64]> {
        self.gas(FUEL)
    }

    /// Oxygène, en kg/m³.
    pub fn oxygen(&self) -> Option<&[f64]> {
        self.gas(OXYGEN)
    }

    /// Fumée, en kg/m³.
    pub fn smoke(&self) -> Option<&[f64]> {
        self.gas(SMOKE)
    }
}
