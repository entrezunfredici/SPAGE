//! Courbes d'équilibre entre deux états, en K et Pa. Sources dans la fiche.

use engine_core::DVec3;

/// Constante des gaz parfaits, en J/(mol·K).
pub(crate) const GAS_CONSTANT: f64 = 8.314_462_618;

/// Où trouver les équilibres d'une substance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Curves {
    /// IAPWS R14-08 (fusion, sublimation) et R7-97 (ébullition).
    Water,
    /// Span et Wagner (1996).
    CarbonDioxide,
    /// Clausius-Clapeyron intégré : vapeur parfaite, chaleurs massiques constantes. La
    /// température de fusion ne dépend pas de la pression.
    Metal {
        /// Capacités du solide, du liquide et du gaz, en J/(mol·K).
        capacity: DVec3,
        /// Chaleurs de fusion et d'ébullition, en J/mol.
        latent: [f64; 2],
        melting: f64,
        /// Température d'ébullition sous 1 bar.
        boiling: f64,
    },
}

impl Curves {
    /// Pression de vapeur au-dessus du liquide.
    pub(crate) fn boiling(self, t: f64) -> f64 {
        match self {
            Self::Water => {
                const N: [f64; 10] = [
                    0.116_705_214_527_67e4,
                    -0.724_213_167_032_06e6,
                    -0.170_738_469_400_92e2,
                    0.120_208_247_024_70e5,
                    -0.323_255_503_223_33e7,
                    0.149_151_086_135_30e2,
                    -0.482_326_573_615_91e4,
                    0.405_113_405_420_57e6,
                    -0.238_555_575_678_49,
                    0.650_175_348_447_98e3,
                ];
                let x = t + N[8] / (t - N[9]);
                let a = x * x + N[0] * x + N[1];
                let b = N[2] * x * x + N[3] * x + N[4];
                let c = N[5] * x * x + N[6] * x + N[7];
                1e6 * (2.0 * c / (-b + (b * b - 4.0 * a * c).sqrt())).powi(4)
            }
            Self::CarbonDioxide => {
                let x = 1.0 - t / 304.1282;
                let sum = -7.060_208_7 * x + 1.939_121_8 * x.powf(1.5)
                    - 1.646_359_7 * x * x
                    - 3.299_563_4 * x.powi(4);
                7.3773e6 * (sum * 304.1282 / t).exp()
            }
            Self::Metal {
                capacity,
                latent,
                boiling,
                ..
            } => 1e5 * clapeyron(latent[1], capacity.z - capacity.y, boiling, t),
        }
    }

    /// Pression de vapeur au-dessus du solide.
    pub(crate) fn sublimation(self, t: f64) -> f64 {
        match self {
            Self::Water => {
                let x = t / 273.16;
                let sum = -0.212_144_006e2 * x.powf(0.333_333_333e-2)
                    + 0.273_203_819e2 * x.powf(0.120_666_667e1)
                    - 0.610_598_130e1 * x.powf(0.170_333_333e1);
                611.657 * (sum / x).exp()
            }
            Self::CarbonDioxide => {
                let x = 1.0 - t / 216.592;
                let sum = -14.740_846 * x + 2.432_701_5 * x.powf(1.9) - 5.306_177_8 * x.powf(2.9);
                0.517_95e6 * (sum * 216.592 / t).exp()
            }
            Self::Metal {
                capacity,
                latent,
                melting,
                boiling,
            } => {
                let vapor = latent[0] + latent[1] + (capacity.z - capacity.y) * (melting - boiling);
                self.boiling(melting) * clapeyron(vapor, capacity.z - capacity.x, melting, t)
            }
        }
    }

    /// Température où le solide fond sous la pression `p`, au-dessus du point triple.
    pub(crate) fn melting(self, p: f64) -> Option<f64> {
        match self {
            Self::Water => {
                // Une glace par intervalle de pression : Ih, III, V, VI, VII.
                const REDUCED: [[f64; 4]; 3] = [
                    [251.165, 208.566e6, 0.299_948, 60.0],
                    [256.164, 350.1e6, 1.187_21, 8.0],
                    [273.31, 632.4e6, 1.074_76, 4.6],
                ];
                if p <= REDUCED[0][1] {
                    let ice = |t: f64| {
                        let x = t / 273.16;
                        611.657
                            * (1.0
                                + 0.119_539_337e7 * (1.0 - x.powi(3))
                                + 0.808_183_159e5 * (1.0 - x.powf(25.75))
                                + 0.333_826_860e4 * (1.0 - x.powf(103.75)))
                    };
                    return Some(crossing(ice, p, [251.165, 273.16]));
                }
                // p / p* = 1 − a (1 − θ^b), qui s'inverse.
                let next = [REDUCED[1][1], REDUCED[2][1], 2216e6];
                for ([t, start, a, b], end) in REDUCED.into_iter().zip(next) {
                    if p <= end {
                        return Some(t * (1.0 - (1.0 - p / start) / a).powf(1.0 / b));
                    }
                }
                let ice = |t: f64| {
                    let x = t / 355.0;
                    let sum = 0.173_683e1 * (1.0 - 1.0 / x) - 0.544_606e-1 * (1.0 - x.powi(5))
                        + 0.806_106e-7 * (1.0 - x.powi(22));
                    2216e6 * sum.exp()
                };
                (p <= ice(715.0)).then(|| crossing(ice, p, [355.0, 715.0]))
            }
            Self::CarbonDioxide => {
                // p / p_t = 1 + a x + b x², avec x = T / T_t − 1.
                let (a, b) = (1955.5390, 2055.4593);
                let x = 2.0 * (p / 0.517_95e6 - 1.0)
                    / (a + (a * a + 4.0 * b * (p / 0.517_95e6 - 1.0)).sqrt());
                Some(216.592 * (1.0 + x)).filter(|t| *t <= 270.0)
            }
            Self::Metal { melting, .. } => (p <= 1e7).then_some(melting),
        }
    }
}

/// `p(T) / p(T₀)`, pour une chaleur `heat` (J/mol) en `T₀` qui varie de `change` par K.
fn clapeyron(heat: f64, change: f64, start: f64, t: f64) -> f64 {
    let constant = heat - change * start;
    ((constant * (1.0 / start - 1.0 / t) + change * (t / start).ln()) / GAS_CONSTANT).exp()
}

/// Où la fonction monotone `f` vaut `value`, entre `low` et `high`.
pub(crate) fn crossing(f: impl Fn(f64) -> f64, value: f64, [mut low, mut high]: [f64; 2]) -> f64 {
    let rises = f(high) > f(low);
    loop {
        let middle = 0.5 * (low + high);
        if middle <= low || middle >= high {
            return middle;
        }
        if (f(middle) < value) == rises {
            low = middle;
        } else {
            high = middle;
        }
    }
}
