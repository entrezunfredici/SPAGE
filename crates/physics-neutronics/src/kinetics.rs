//! Cinétique ponctuelle : `dn/dt = (ρ − β) n / Λ + Σ λᵢ Cᵢ + S`,
//! `dCᵢ/dt = βᵢ n / Λ − λᵢ Cᵢ`, et chaleur résiduelle des produits de fission.
//!
//! Six groupes de neutrons retardés de Keepin (1957) pour l'uranium 235, repris
//! d'une thèse (arXiv 2101.09338, tableau E.1). Parts totales `β` : 0,0065 (U-235)
//! et 0,0021 (Pu-239), valeurs usuelles rappelées de mémoire.

/// Énergie utile d'une fission, environ 200 MeV, en J.
pub const FISSION_ENERGY: f64 = 3.204e-11;

const DECAY: [f64; 6] = [0.0127, 0.0317, 0.1156, 0.311, 1.397, 3.872];
const SHARE: [f64; 6] = [0.038, 0.213, 0.188, 0.407, 0.128, 0.026];

/// Ce qui fissionne surtout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fuel {
    /// Uranium 235.
    Uranium,
    /// Plutonium 239.
    Plutonium,
}

impl Fuel {
    /// Part des neutrons retardés.
    pub fn delayed(self) -> f64 {
        match self {
            Self::Uranium => 0.0065,
            Self::Plutonium => 0.0021,
        }
    }
}

/// Population de neutrons d'un cœur, comptée en **fissions par seconde**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kinetics {
    /// Fissions par seconde.
    pub rate: f64,
    precursors: [f64; 6],
    fuel: Fuel,
}

impl Kinetics {
    /// Cœur éteint.
    pub fn new(fuel: Fuel) -> Self {
        Self {
            rate: 0.0,
            precursors: [0.0; 6],
            fuel,
        }
    }

    /// Cœur depuis longtemps à `rate` fissions par seconde.
    pub fn steady(fuel: Fuel, rate: f64, generation: f64) -> Self {
        let mut all = Self::new(fuel);
        all.rate = rate;
        for i in 0..6 {
            all.precursors[i] = SHARE[i] * fuel.delayed() * rate / (generation * DECAY[i]);
        }
        all
    }

    /// Avance de `time` s à réactivité `ρ = (k − 1)/k` et temps de génération `Λ`
    /// (s) constants ; `source` : fissions par seconde ajoutées par seconde. Rend le
    /// nombre de fissions. Schéma implicite, à pas coupé tant que la croissance par
    /// pas dépasse 2 %.
    pub fn advance(&mut self, rho: f64, generation: f64, source: f64, time: f64) -> f64 {
        let beta = self.fuel.delayed();
        let mut left = time;
        let mut fissions = 0.0;
        for _ in 0..200_000 {
            if left <= 0.0 || !self.rate.is_finite() {
                break;
            }
            let fastest = (rho - beta).abs() / generation;
            // Loin du prompt critique, les neutrons suivent les précurseurs.
            let step = if rho < beta {
                left.min(0.05)
            } else {
                left.min(0.02 / fastest.max(1e-9))
            };
            let mut delayed = 0.0;
            let mut feed = 0.0;
            for i in 0..6 {
                let damping = 1.0 + step * DECAY[i];
                delayed += DECAY[i] * self.precursors[i] / damping;
                feed += DECAY[i] * step * SHARE[i] * beta / generation / damping;
            }
            let denominator = 1.0 - step * ((rho - beta) / generation + feed);
            let rate = ((self.rate + step * (delayed + source)) / denominator.max(1e-6)).max(0.0);
            for i in 0..6 {
                self.precursors[i] = (self.precursors[i]
                    + step * SHARE[i] * beta * rate / generation)
                    / (1.0 + step * DECAY[i]);
            }
            fissions += 0.5 * (self.rate + rate) * step;
            self.rate = rate;
            left -= step;
        }
        fissions
    }
}

/// Iode 135 et xénon 135 d'un cœur : le xénon, très avide de neutrons lents, s'y
/// accumule en marche et encore plus juste après l'arrêt.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Xenon {
    /// Noyaux d'iode 135 et de xénon 135.
    pub iodine: f64,
    /// Noyaux de xénon 135.
    pub xenon: f64,
}

/// Demi-vies 6,58 h et 9,14 h ; section 2,65 Mbarn (Wikipedia, « Xenon-135 »).
const IODINE: f64 = std::f64::consts::LN_2 / (6.58 * 3600.0);
const XENON: f64 = std::f64::consts::LN_2 / (9.14 * 3600.0);
const XENON_CAPTURE: f64 = 2.65e-22;
/// Noyaux par fission de l'U 235 : iode (avec le tellure qui y mène) et xénon
/// direct, valeurs usuelles rappelées de mémoire.
const YIELDS: [f64; 2] = [0.061, 0.003];

impl Xenon {
    /// Avance de `time` s à `rate` fissions par seconde, dans un flux lent moyen de
    /// `flux` m⁻² s⁻¹ sur le combustible.
    pub fn advance(&mut self, rate: f64, flux: f64, time: f64) {
        let steps = (time / 600.0).ceil().max(1.0);
        let h = time / steps;
        let removal = XENON + XENON_CAPTURE * flux.max(0.0);
        for _ in 0..steps as usize {
            // Solution exacte à taux constants sur le pas.
            let settle = |now: f64, gain: f64, loss: f64| {
                let steady = gain / loss;
                steady + (now - steady) * (-loss * h).exp()
            };
            let iodine = settle(self.iodine, YIELDS[0] * rate, IODINE);
            let fed = IODINE * 0.5 * (self.iodine + iodine) + YIELDS[1] * rate;
            self.xenon = settle(self.xenon, fed, removal);
            self.iodine = iodine;
        }
    }

    /// Réactivité prise par le xénon : ses captures rapportées aux neutrons nés,
    /// `σ X (φ / F) / ν`, où `φ / F` (flux lent par fission et par seconde) ne
    /// dépend que de la forme du cœur.
    pub fn worth(&self, flux_per_fission: f64) -> f64 {
        XENON_CAPTURE * self.xenon * flux_per_fission / 2.43
    }
}

/// Chaleur des produits de fission, loi de Way et Wigner (rappelée de mémoire) :
/// l'énergie `E` des fissions ressort à la puissance `0,0132 E (t)^−1,2`, soit 6,6 %
/// de `E` en tout à partir d'une seconde.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DecayHeat {
    /// `(âge en s, énergie de fission en J)`.
    past: Vec<(f64, f64)>,
}

impl DecayHeat {
    /// Fait vieillir de `time` s, ajoute `energy` J de fissions, et rend la
    /// puissance résiduelle en W.
    pub fn advance(&mut self, energy: f64, time: f64) -> f64 {
        self.past.iter_mut().for_each(|(age, _)| *age += time);
        match self.past.last_mut() {
            Some((age, total)) if *age < 1.0 => *total += energy,
            _ if energy > 0.0 => self.past.push((0.0, energy)),
            _ => {}
        }
        // Les tranches d'âges voisins sont réunies.
        let mut i = 0;
        while i + 1 < self.past.len() {
            let (old, young) = (self.past[i], self.past[i + 1]);
            if old.0 < 1.1 * young.0 && young.0 > 1.0 {
                let total = old.1 + young.1;
                let age = (old.0 * old.1 + young.0 * young.1) / total.max(f64::MIN_POSITIVE);
                self.past[i] = (age, total);
                self.past.remove(i + 1);
            } else {
                i += 1;
            }
        }
        (self.past.iter())
            .map(|&(age, energy)| 0.0132 * energy * age.max(1.0).powf(-1.2))
            .sum()
    }
}
