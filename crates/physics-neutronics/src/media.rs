//! Milieux à deux groupes : « rapide » (`0`) et « lent » (`1`).
//!
//! Les jeux de l'uranium 235, du plutonium 239, du cœur à eau et de l'eau sont ceux
//! de Sood, Forster et Parsons, *Analytical Benchmark Test Set for Criticality Code
//! Verification* (LA-13511 ; LA-UR-01-3082). Les autres matières sont **estimées** à
//! partir des sections thermiques (Sears, tables du NIST) et du ralentissement par
//! chocs élastiques.

/// Un groupe d'énergie : sections macroscopiques en m⁻¹.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Group {
    /// Fission.
    pub fission: f64,
    /// Capture sans fission.
    pub capture: f64,
    /// Diffusion qui reste dans le groupe.
    pub within: f64,
    /// Diffusion vers le groupe lent (nulle pour le groupe lent).
    pub down: f64,
    /// Neutrons par fission.
    pub nu: f64,
    /// Part des neutrons de fission qui naissent dans ce groupe.
    pub birth: f64,
    /// Vitesse des neutrons du groupe, m/s.
    pub speed: f64,
}

impl Group {
    /// Ce qui retire un neutron du groupe, m⁻¹.
    pub fn removal(&self) -> f64 {
        self.fission + self.capture + self.down
    }

    /// Coefficient de diffusion `D = 1 / (3 Σ)`, m.
    pub fn diffusion(&self) -> f64 {
        1.0 / (3.0 * (self.removal() + self.within))
    }
}

/// Un milieu.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Medium {
    /// Groupe rapide, puis lent.
    pub groups: [Group; 2],
}

/// Noyau d'un milieu estimé : sections **thermiques** en barns (Sears, noyau lié).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nucleus {
    /// Nombre de masse.
    pub mass: f64,
    /// Diffusion.
    pub scattering: f64,
    /// Absorption à 2200 m/s.
    pub absorption: f64,
}

impl Nucleus {
    const fn new(mass: f64, scattering: f64, absorption: f64) -> Self {
        Self {
            mass,
            scattering,
            absorption,
        }
    }
    /// Hydrogène.
    pub const H: Self = Self::new(1.0, 82.02, 0.3326);
    /// Béryllium.
    pub const BE: Self = Self::new(9.0, 7.63, 0.0076);
    /// Bore naturel.
    pub const B: Self = Self::new(10.8, 5.24, 767.0);
    /// Carbone pur.
    pub const C: Self = Self::new(12.0, 5.551, 0.0035);
    /// Graphite nucléaire AGOT de la première pile : ses impuretés comprises,
    /// 4,97 mb (Fermi, *Collected Papers*, cité par Wikipedia « Nuclear graphite »).
    pub const GRAPHITE: Self = Self::new(12.0, 5.551, 0.004_97);
    /// Oxygène.
    pub const O: Self = Self::new(16.0, 4.232, 0.000_19);
    /// Sodium.
    pub const NA: Self = Self::new(23.0, 3.28, 0.53);
    /// Aluminium.
    pub const AL: Self = Self::new(27.0, 1.503, 0.231);
    /// Silicium.
    pub const SI: Self = Self::new(28.1, 2.167, 0.171);
    /// Fer.
    pub const FE: Self = Self::new(55.8, 11.62, 2.56);
    /// Cuivre.
    pub const CU: Self = Self::new(63.5, 8.03, 3.78);
    /// Cadmium.
    pub const CD: Self = Self::new(112.4, 6.5, 2520.0);
    /// Tungstène.
    pub const W: Self = Self::new(183.8, 4.6, 18.3);
    /// Plomb.
    pub const PB: Self = Self::new(207.2, 11.118, 0.171);
    /// Uranium 238.
    pub const U238: Self = Self::new(238.0, 8.871, 2.68);
}

/// Vitesses à 1 MeV et à la température ambiante, m/s.
const FAST: f64 = 1.38e7;
const THERMAL: f64 = 2200.0;

/// Largeur du ralentissement, de 1 MeV à 0,025 eV, en léthargie.
fn lethargy() -> f64 {
    (1e6_f64 / 0.0253).ln()
}

/// Jeu du benchmark, en cm⁻¹ : `ν, Σf, Σc, Σs dans le groupe, Σs vers le lent, χ`.
fn set(fast: [f64; 6], slow: [f64; 6], speeds: [f64; 2]) -> Medium {
    let group = |v: [f64; 6], speed| Group {
        nu: v[0],
        fission: 100.0 * v[1],
        capture: 100.0 * v[2],
        within: 100.0 * v[3],
        down: 100.0 * v[4],
        birth: v[5],
        speed,
    };
    Medium {
        groups: [group(fast, speeds[0]), group(slow, speeds[1])],
    }
}

impl Medium {
    /// Uranium 235 métal (`PU/U-2` du benchmark : spectre rapide).
    pub fn uranium_235() -> Self {
        set(
            [2.70, 0.061_92, 0.003_84, 0.078_24, 0.072, 0.575],
            [2.50, 0.069_12, 0.013_44, 0.263_04, 0.0, 0.425],
            [FAST, 0.4 * FAST],
        )
    }

    /// Plutonium 239 métal (spectre rapide).
    pub fn plutonium_239() -> Self {
        set(
            [3.10, 0.0936, 0.0048, 0.0792, 0.0432, 0.575],
            [2.93, 0.085_44, 0.0144, 0.236_16, 0.0, 0.425],
            [FAST, 0.4 * FAST],
        )
    }

    /// Cœur d'un réacteur de recherche : uranium enrichi à 93 % dans de l'eau.
    pub fn water_core() -> Self {
        set(
            [2.50, 0.001_048_4, 0.001_004_6, 0.625_68, 0.029_227, 1.0],
            [2.50, 0.050_632, 0.025_788, 2.443_83, 0.0, 0.0],
            [FAST, THERMAL],
        )
    }

    /// Eau (réflecteur `H2O (a)` du benchmark).
    pub fn water() -> Self {
        set(
            [0.0, 0.0, 0.000_74, 0.839_75, 0.047_49, 0.0],
            [0.0, 0.0, 0.018_564, 2.875_1, 0.0, 0.0],
            [FAST, THERMAL],
        )
    }

    /// Uranium **naturel** en morceaux (barreaux, billes) : `density` en kg/m³,
    /// `surface` par masse du morceau en m²/kg.
    ///
    /// La capture aux résonances de l'U 238 pendant le ralentissement vient de
    /// l'intégrale effective de Hellstrand (métal) `I = 2,95 + 25,8 √(S/M)` barns,
    /// `S/M` en cm²/g : plus le morceau est gros, plus son cœur est à l'abri. La
    /// fission rapide de l'U 238 (facteur 1,03) est comptée dans `ν`. Les sections
    /// thermiques de l'U 235 portent leurs facteurs de Westcott à 293,6 K (fission
    /// 0,977, capture 0,991 ; Pritychenko et Mughabghab, arXiv 1208.2879).
    pub fn natural_uranium(density: f64, surface: f64) -> Self {
        let nuclei = density / (238.03 * 1.660_539e-27);
        let barn = 1e-28 * nuclei;
        let (light, heavy) = (0.0072, 0.9928);
        let mut medium = Self::estimated(&[(Nucleus::U238, nuclei)]);
        let [fast, slow] = &mut medium.groups;
        let integral = 2.95 + 25.8 * (10.0 * surface.max(0.0)).sqrt();
        fast.capture = heavy * integral / lethargy() * barn;
        fast.nu = 2.43;
        fast.birth = 1.0;
        slow.nu = 2.43 * 1.03;
        slow.fission = light * 585.0 * 0.977 * barn;
        slow.capture = (light * 99.0 * 0.991 + heavy * 2.68) * barn;
        medium
    }

    /// Le même métal en bille de rayon `radius` m, plongée dans un modérateur : son
    /// cœur voit moins de neutrons lents que sa peau. Les sections thermiques sont
    /// divisées par le rapport du flux de surface au flux moyen, en diffusion,
    /// `F = (x²/3) / (x coth x − 1)` avec `x = R √(Σa/D)`.
    pub fn shielded(mut self, radius: f64) -> Self {
        let slow = &mut self.groups[1];
        let absorption = slow.fission + slow.capture;
        let x = radius * (absorption / slow.diffusion()).sqrt();
        if x > 1e-3 {
            let factor = x * x / 3.0 / (x / x.tanh() - 1.0);
            slow.fission /= factor;
            slow.capture /= factor;
        }
        self
    }

    /// Milieu estimé de noyaux `(noyau, noyaux par m³)`.
    pub fn estimated(parts: &[(Nucleus, f64)]) -> Self {
        let mut medium = Self::default();
        let [fast, slow] = &mut medium.groups;
        fast.speed = FAST;
        slow.speed = THERMAL;
        let span = lethargy();
        for &(nucleus, density) in parts {
            let a = nucleus.mass;
            // Section de l'atome libre, et part transportée `1 − 2/(3A)`.
            let free = nucleus.scattering * (a / (a + 1.0)).powi(2);
            let forward = 2.0 / (3.0 * a);
            // Perte de léthargie moyenne par choc.
            let alpha = ((a - 1.0) / (a + 1.0)).powi(2);
            let gain = if alpha > 0.0 {
                1.0 + alpha * alpha.ln() / (1.0 - alpha)
            } else {
                1.0
            };
            let barn = 1e-28 * density;
            let down = free * gain / span * barn;
            fast.down += down;
            fast.within += (free * (1.0 - forward) * barn - down).max(0.0);
            slow.within += free * (1.0 - forward) * barn;
            slow.capture += nucleus.absorption * barn;
        }
        medium
    }

    /// Mélange de deux jeux, `share` du premier et le reste du second, à volume égal.
    pub fn mixed(first: Self, second: Self, share: f64) -> Self {
        let mut medium = first;
        for (g, group) in medium.groups.iter_mut().enumerate() {
            let other = second.groups[g];
            let mix = |a: f64, b: f64| share * a + (1.0 - share) * b;
            let births = [
                share * group.nu * group.fission,
                (1.0 - share) * other.nu * other.fission,
            ];
            let fission = mix(group.fission, other.fission);
            group.nu = if fission > 0.0 {
                (births[0] + births[1]) / fission
            } else {
                0.0
            };
            group.fission = fission;
            group.capture = mix(group.capture, other.capture);
            group.within = mix(group.within, other.within);
            group.down = mix(group.down, other.down);
        }
        medium
    }

    /// La même matière à une densité multipliée par `ratio`.
    pub fn densified(mut self, ratio: f64) -> Self {
        for group in &mut self.groups {
            group.fission *= ratio;
            group.capture *= ratio;
            group.within *= ratio;
            group.down *= ratio;
        }
        self
    }

    /// Facteur de multiplication d'un milieu infini.
    pub fn k_infinite(&self) -> f64 {
        let [fast, slow] = self.groups;
        // Flux lent par neutron rapide, puis bilan des naissances.
        let births = fast.birth + slow.birth;
        if births <= 0.0 || fast.removal() <= 0.0 {
            return 0.0;
        }
        let (a, b) = (fast.nu * fast.fission, slow.nu * slow.fission);
        let loss = slow.removal().max(f64::MIN_POSITIVE);
        let one = fast.birth / fast.removal();
        let two = (slow.birth + fast.down * one) / loss;
        a * one + b * two
    }
}
