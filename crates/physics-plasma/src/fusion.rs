//! Réactions de fusion et leurs réactivités `⟨σv⟩` pour des ions maxwelliens :
//! paramétrage de Bosch et Hale (*Nuclear Fusion* 32, 1992, p. 611), coefficients
//! repris du rapport UWFDM-1268 (université du Wisconsin, tableau 5, à trois
//! chiffres), valables de 0,2 à 100 keV (0,5 à 190 pour D-³He).

/// Unité de masse atomique en MeV/c².
const MEV: f64 = 931.494_103_72;
const DEUTERIUM: f64 = 2.014_101_778;
const TRITIUM: f64 = 3.016_049_281;
const HELIUM_3: f64 = 3.016_029_322;
const HELIUM_4: f64 = 4.002_603_254;
const NEUTRON: f64 = 1.008_664_916;
const HYDROGEN: f64 = 1.007_825_032;

/// Une réaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reaction {
    /// D + T → ⁴He + n.
    DeuteriumTritium,
    /// D + D → ³He + n.
    DeuteriumNeutron,
    /// D + D → T + p.
    DeuteriumProton,
    /// D + ³He → ⁴He + p.
    DeuteriumHelium,
}

impl Reaction {
    /// Énergie libérée, MeV, tirée des masses atomiques (AME).
    pub fn energy(self) -> f64 {
        let (before, after) = match self {
            Self::DeuteriumTritium => (DEUTERIUM + TRITIUM, HELIUM_4 + NEUTRON),
            Self::DeuteriumNeutron => (2.0 * DEUTERIUM, HELIUM_3 + NEUTRON),
            Self::DeuteriumProton => (2.0 * DEUTERIUM, TRITIUM + HYDROGEN),
            Self::DeuteriumHelium => (DEUTERIUM + HELIUM_3, HELIUM_4 + HYDROGEN),
        };
        (before - after) * MEV
    }

    /// Part de cette énergie emportée par le neutron, qui quitte le plasma.
    pub fn neutron_share(self) -> f64 {
        // Quantité de mouvement nulle : chacun prend en raison inverse de sa masse.
        match self {
            Self::DeuteriumTritium => HELIUM_4 / (HELIUM_4 + NEUTRON),
            Self::DeuteriumNeutron => HELIUM_3 / (HELIUM_3 + NEUTRON),
            _ => 0.0,
        }
    }

    /// Réactivité `⟨σv⟩` à la température ionique `temperature` keV, m³/s. Nulle
    /// sous 0,2 keV ; au-delà de la plage, la dernière valeur de celle-ci.
    pub fn reactivity(self, temperature: f64) -> f64 {
        if temperature.is_nan() || temperature < 0.2 {
            return 0.0;
        }
        let (gamow, mass, c, top): (f64, f64, [f64; 7], f64) = match self {
            Self::DeuteriumTritium => (
                34.3827,
                1_124_656.0,
                [
                    1.17e-9, 1.51e-2, 7.52e-2, 4.61e-3, 1.35e-2, -1.07e-4, 1.37e-5,
                ],
                100.0,
            ),
            Self::DeuteriumNeutron => (
                31.3970,
                937_814.0,
                [5.43e-12, 5.86e-3, 7.68e-3, 0.0, -2.96e-6, 0.0, 0.0],
                100.0,
            ),
            Self::DeuteriumProton => (
                31.3970,
                937_814.0,
                [5.66e-12, 3.41e-3, 1.99e-3, 0.0, 1.05e-5, 0.0, 0.0],
                100.0,
            ),
            Self::DeuteriumHelium => (
                68.7508,
                1_124_572.0,
                [5.51e-10, 6.42e-3, -2.03e-3, -1.91e-5, 1.36e-4, 0.0, 0.0],
                190.0,
            ),
        };
        let t = temperature.min(top);
        let [c1, c2, c3, c4, c5, c6, c7] = c;
        let rational = t * (c2 + t * (c4 + t * c6)) / (1.0 + t * (c3 + t * (c5 + t * c7)));
        let theta = t / (1.0 - rational);
        let xi = (gamow * gamow / (4.0 * theta)).cbrt();
        1e-6 * c1 * theta * (xi / (mass * t * t * t)).sqrt() * (-3.0 * xi).exp()
    }
}
