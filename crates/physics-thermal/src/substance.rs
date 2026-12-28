use engine_core::DVec3;

use crate::{
    Melting, ThermalError,
    curves::{Curves, crossing},
};

/// État d'une substance pure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Solide.
    Solid,
    /// Liquide.
    Liquid,
    /// Gaz.
    Gas,
    /// Au-delà du point critique : ni liquide ni gaz, et sans ébullition.
    Supercritical,
}

/// Substance à l'équilibre : température (K) et part de la masse dans chaque état. Un
/// fluide supercritique compte comme du gaz.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Equilibrium {
    /// En K.
    pub temperature: f64,
    /// Part solide.
    pub solid: f64,
    /// Part liquide.
    pub liquid: f64,
    /// Part gazeuse.
    pub gas: f64,
}

/// Substance pure. L'énergie est l'enthalpie massique, nulle pour le solide au point
/// triple : à pression constante, la chaleur reçue est sa variation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Substance {
    name: &'static str,
    curves: Curves,
    /// En kg/mol.
    molar_mass: f64,
    /// Point triple : K, Pa.
    triple: [f64; 2],
    /// Point critique : K, Pa.
    critical: Option<[f64; 2]>,
    /// Chaleurs massiques du solide, du liquide et du gaz, en J/(kg·K).
    capacity: DVec3,
    /// Chaleur de fusion au point triple, en J/kg.
    fusion: f64,
    /// Chaleur d'ébullition (J/kg) à une température (K).
    vaporization: [f64; 2],
    /// Exposant de Watson : cette chaleur varie comme `(T_c − T)` à cette puissance.
    fading: f64,
    /// Plus basse température de la courbe de sublimation.
    coldest: f64,
}

impl Substance {
    /// Eau, jusqu'à 20 GPa : les glaces Ih, III, V, VI et VII comptent pour un seul solide.
    pub fn water() -> Self {
        Self {
            name: "eau",
            curves: Curves::Water,
            molar_mass: 18.015_268e-3,
            triple: [273.16, 611.657],
            critical: Some([647.096, 22.064e6]),
            capacity: DVec3::new(2096.7, 4200.0, 1964.0),
            fusion: 333.4e3,
            vaporization: [2437.3e3, 300.0],
            fading: 0.3275,
            coldest: 50.0,
        }
    }

    /// Dioxyde de carbone, jusqu'à 270 K sur sa courbe de fusion.
    pub fn carbon_dioxide() -> Self {
        Self {
            name: "dioxyde de carbone",
            curves: Curves::CarbonDioxide,
            molar_mass: 44.0098e-3,
            triple: [216.592, 0.517_95e6],
            critical: Some([304.1282, 7.3773e6]),
            capacity: DVec3::new(1380.0, 2026.0, 850.0),
            fusion: 189.4e3,
            vaporization: [350.38e3, 216.592],
            fading: 0.3983,
            coldest: 100.0,
        }
    }

    /// Fer, jusqu'à 10 MPa.
    pub fn iron() -> Self {
        Self::metal(
            "fer",
            55.845e-3,
            DVec3::new(38.82, 46.024, 26.0),
            [13.807e3, 349.585e3],
            [1809.0, 3133.345],
        )
    }

    /// Aluminium, jusqu'à 10 MPa.
    pub fn aluminium() -> Self {
        Self::metal(
            "aluminium",
            26.9815e-3,
            DVec3::new(28.30, 31.751, 20.8),
            [10.711e3, 294.0e3],
            [933.45, 2790.812],
        )
    }

    /// Cuivre, jusqu'à 10 MPa.
    pub fn copper() -> Self {
        Self::metal(
            "cuivre",
            63.546e-3,
            DVec3::new(27.98, 32.844, 22.8),
            [13.138e3, 300.65e3],
            [1358.0, 2843.261],
        )
    }

    /// Masse molaire (kg/mol), capacités (J/(mol·K)), chaleurs de fusion et d'ébullition
    /// (J/mol), et leurs températures sous 1 bar (K).
    fn metal(
        name: &'static str,
        molar_mass: f64,
        capacity: DVec3,
        latent: [f64; 2],
        [melting, boiling]: [f64; 2],
    ) -> Self {
        let curves = Curves::Metal {
            capacity,
            latent,
            melting,
            boiling,
        };
        Self {
            name,
            curves,
            molar_mass,
            triple: [melting, curves.boiling(melting)],
            critical: None,
            capacity: capacity / molar_mass,
            fusion: latent[0] / molar_mass,
            vaporization: [latent[1] / molar_mass, boiling],
            fading: 0.0,
            coldest: 298.15,
        }
    }

    /// Nom français.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// Masse molaire, en kg/mol.
    pub fn molar_mass(&self) -> f64 {
        self.molar_mass
    }

    /// Température (K) et pression (Pa) où les trois états coexistent.
    pub fn triple_point(&self) -> [f64; 2] {
        self.triple
    }

    /// Température (K) et pression (Pa) au-delà desquelles liquide et gaz se confondent ;
    /// `None` si elles ne sont pas connues ici.
    pub fn critical_point(&self) -> Option<[f64; 2]> {
        self.critical
    }

    /// État stable à la température `t` (K) et sous la pression `p` (Pa).
    pub fn state(&self, t: f64, p: f64) -> Result<State, ThermalError> {
        if !(t.is_finite() && t > 0.0) {
            return Err(ThermalError::InvalidInput(
                "température strictement positive",
            ));
        }
        let [solid, liquid] = self.limits(p)?;
        Ok(if t < solid {
            State::Solid
        } else if t < liquid {
            State::Liquid
        } else if self.critical.is_some_and(|[_, most]| p >= most) {
            State::Supercritical
        } else {
            State::Gas
        })
    }

    /// Températures (K) où finissent le solide puis le liquide sous la pression `p` (Pa).
    /// Égales sous la pression du point triple : le solide se sublime.
    fn limits(&self, p: f64) -> Result<[f64; 2], ThermalError> {
        if !(p.is_finite() && p > 0.0) {
            return Err(ThermalError::InvalidInput("pression strictement positive"));
        }
        let [triple, start] = self.triple;
        if p < start {
            if p < self.curves.sublimation(self.coldest) {
                return Err(ThermalError::OutOfRange);
            }
            let t = crossing(|t| self.curves.sublimation(t), p, [self.coldest, triple]);
            return Ok([t, t]);
        }
        let melting = self.curves.melting(p).ok_or(ThermalError::OutOfRange)?;
        let end = match self.critical {
            Some([t, most]) if p >= most => t.max(melting),
            Some([t, _]) => crossing(|t| self.curves.boiling(t), p, [triple, t]),
            // Largement au-dessus de l'ébullition des métaux sous 10 MPa.
            None => crossing(|t| self.curves.boiling(t), p, [triple, 6.0 * triple]),
        };
        Ok([melting, end])
    }

    /// Température de fusion (K) sous la pression `p` (Pa) ; `None` si le solide ne fond
    /// pas, mais se sublime.
    pub fn melting_temperature(&self, p: f64) -> Result<Option<f64>, ThermalError> {
        let [solid, _] = self.limits(p)?;
        Ok((p >= self.triple[1]).then_some(solid))
    }

    /// Température d'ébullition (K) sous la pression `p` (Pa) ; `None` sans ébullition :
    /// sous le point triple ou au-delà du point critique.
    pub fn boiling_temperature(&self, p: f64) -> Result<Option<f64>, ThermalError> {
        let [_, liquid] = self.limits(p)?;
        let boils = p >= self.triple[1] && self.critical.is_none_or(|[_, most]| p < most);
        Ok(boils.then_some(liquid))
    }

    /// Pression (Pa) de la vapeur à l'équilibre avec le solide ou le liquide à `t` (K).
    pub fn vapor_pressure(&self, t: f64) -> Result<f64, ThermalError> {
        let hottest = self.critical.map_or(3.0 * self.triple[0], |[t, _]| t);
        if !(self.coldest..=hottest).contains(&t) {
            return Err(ThermalError::OutOfRange);
        }
        Ok(if t < self.triple[0] {
            self.curves.sublimation(t)
        } else {
            self.curves.boiling(t)
        })
    }

    /// Chaleur d'ébullition (J/kg) à `t` (K) ; nulle au point critique.
    pub fn vaporization_heat(&self, t: f64) -> f64 {
        let [heat, at] = self.vaporization;
        match self.critical {
            Some([end, _]) => heat * ((end - t).max(0.0) / (end - at)).powf(self.fading),
            None => heat + (self.capacity.z - self.capacity.y) * (t - at),
        }
    }

    /// Chaleur de fusion (J/kg) à `t` (K).
    pub fn fusion_heat(&self, t: f64) -> f64 {
        self.fusion + (self.capacity.y - self.capacity.x) * (t - self.triple[0])
    }

    /// Fusion sous la pression `p` (Pa), pour un calcul où rien ne bout.
    pub fn melting(&self, p: f64) -> Result<Melting, ThermalError> {
        let t = (self.melting_temperature(p)?).ok_or(ThermalError::OutOfRange)?;
        Melting::new(
            [t, t],
            [self.capacity.x, self.capacity.y],
            self.fusion_heat(t),
        )
    }

    /// Énergies aux bouts des paliers sous la pression `p` : fin du solide, début et fin du
    /// liquide, début du gaz.
    fn steps(&self, [solid, liquid]: [f64; 2], p: f64) -> [f64; 4] {
        let [triple, start] = self.triple;
        let ice = self.capacity.x * (solid - triple);
        if p < start {
            let gas =
                self.fusion + self.vaporization_heat(triple) + self.capacity.z * (solid - triple);
            return [ice, ice, ice, gas];
        }
        let water = |t: f64| self.fusion + self.capacity.y * (t - triple);
        let boils = self.critical.is_none_or(|[_, most]| p < most);
        let boiling = if boils {
            self.vaporization_heat(liquid)
        } else {
            0.0
        };
        [ice, water(solid), water(liquid), water(liquid) + boiling]
    }

    /// Énergie (J/kg) à `t` (K) sous `p` (Pa), dans l'état stable.
    pub fn energy(&self, t: f64, p: f64) -> Result<f64, ThermalError> {
        let state = self.state(t, p)?;
        let limits = self.limits(p)?;
        let steps = self.steps(limits, p);
        Ok(match state {
            State::Solid => steps[0] + self.capacity.x * (t - limits[0]),
            State::Liquid => steps[1] + self.capacity.y * (t - limits[0]),
            State::Gas | State::Supercritical => steps[3] + self.capacity.z * (t - limits[1]),
        })
    }

    /// Température et états sous la pression `p` (Pa) d'une substance d'énergie `energy`
    /// (J/kg) : pendant un changement d'état, la chaleur change les parts, pas la
    /// température.
    pub fn equilibrium(&self, energy: f64, p: f64) -> Result<Equilibrium, ThermalError> {
        let limits = self.limits(p)?;
        let [ice, start, end, gas] = self.steps(limits, p);
        if !energy.is_finite() || energy <= ice - self.capacity.x * limits[0] {
            return Err(ThermalError::InvalidInput(
                "énergie au-dessus du zéro absolu",
            ));
        }
        let at = |temperature, [solid, liquid, gas]: [f64; 3]| Equilibrium {
            temperature,
            solid,
            liquid,
            gas,
        };
        Ok(if energy <= ice {
            let t = limits[0] + (energy - ice) / self.capacity.x;
            at(t, [1.0, 0.0, 0.0])
        } else if energy < start {
            let share = (energy - ice) / (start - ice);
            at(limits[0], [1.0 - share, share, 0.0])
        } else if energy >= gas {
            let t = limits[1] + (energy - gas) / self.capacity.z;
            at(t, [0.0, 0.0, 1.0])
        } else if energy <= end {
            let t = limits[0] + (energy - start) / self.capacity.y;
            at(t, [0.0, 1.0, 0.0])
        } else {
            let share = (energy - end) / (gas - end);
            // Sous le point triple, c'est le solide qui passe au gaz.
            let left = if p < self.triple[1] {
                [1.0 - share, 0.0, share]
            } else {
                [0.0, 1.0 - share, share]
            };
            at(limits[1], left)
        })
    }

    /// Entropie (J/(kg·K)) d'une substance d'énergie `energy` (J/kg) sous `p` (Pa), nulle
    /// pour le solide au point triple. À pression constante, `T ds` est la chaleur reçue.
    pub fn entropy_of(&self, energy: f64, p: f64) -> Result<f64, ThermalError> {
        let t = self.equilibrium(energy, p)?.temperature;
        let [solid, liquid] = self.limits(p)?;
        let [ice, start, end, gas] = self.steps([solid, liquid], p);
        // Chaque état et chaque changement d'état ajoute la part déjà parcourue.
        let warmed = |c: f64, from: f64, to: f64| c * (t.clamp(from, to) / from).ln();
        let changed = |from: f64, to: f64, t: f64| (energy.clamp(from, to) - from) / t;
        let [cold, wet, dry] = self.capacity.to_array();
        Ok(cold * (t.min(solid) / self.triple[0]).ln()
            + changed(ice, start, solid)
            + warmed(wet, solid, liquid)
            + changed(end, gas, liquid)
            + warmed(dry, liquid, f64::INFINITY))
    }

    /// Entropie (J/(kg·K)) à `t` (K) sous `p` (Pa), dans l'état stable.
    pub fn entropy(&self, t: f64, p: f64) -> Result<f64, ThermalError> {
        self.entropy_of(self.energy(t, p)?, p)
    }

    /// Énergie (J/kg) qui donne l'entropie `entropy` (J/(kg·K)) sous `p` (Pa) : où mène une
    /// détente lente et sans chaleur. Refusée au-delà de 10 000 K.
    pub fn energy_at_entropy(&self, entropy: f64, p: f64) -> Result<f64, ThermalError> {
        let limits = self.limits(p)?;
        let [ice, _, _, gas] = self.steps(limits, p);
        let coldest = ice - 0.999 * self.capacity.x * limits[0];
        let hottest = gas + self.capacity.z * (1e4 - limits[1]);
        let ends = [self.entropy_of(coldest, p)?, self.entropy_of(hottest, p)?];
        if !(ends[0]..=ends[1]).contains(&entropy) {
            return Err(ThermalError::OutOfRange);
        }
        Ok(crossing(
            |e| self.entropy_of(e, p).unwrap_or(f64::NAN),
            entropy,
            [coldest, hottest],
        ))
    }
}
