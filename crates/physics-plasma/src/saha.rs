//! Ionisation d'un gaz à l'équilibre thermodynamique local (équation de Saha, poids
//! statistiques pris égaux) : `nₑ n_{z+1} / n_z = 2 (2π mₑ k T / h²)^{3/2} e^{−χ/T}`.
//!
//! Elle vaut pour les arcs, les flammes et les étoiles, **pas** pour les décharges
//! froides (néon), où les électrons sont bien plus chauds que le gaz.

/// Gaz d'un seul élément, avec ses deux premières énergies d'ionisation en eV
/// (NIST ASD ; les premières vérifiées par une recherche, les secondes sur la page
/// Wikipedia des énergies d'ionisation).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Element {
    /// Symbole.
    pub symbol: &'static str,
    /// Première, puis seconde énergie d'ionisation (infinie s'il n'y en a pas).
    pub energies: [f64; 2],
}

impl Element {
    /// Hydrogène.
    pub const HYDROGEN: Self = Self::new("H", [13.598, f64::INFINITY]);
    /// Hélium.
    pub const HELIUM: Self = Self::new("HE", [24.587, 54.418]);
    /// Azote.
    pub const NITROGEN: Self = Self::new("N", [14.534, 29.601]);
    /// Néon.
    pub const NEON: Self = Self::new("NE", [21.565, 40.963]);
    /// Sodium.
    pub const SODIUM: Self = Self::new("NA", [5.139, 47.286]);
    /// Argon.
    pub const ARGON: Self = Self::new("AR", [15.760, 27.630]);
    /// Cuivre.
    pub const COPPER: Self = Self::new("CU", [7.726, 20.292]);

    const fn new(symbol: &'static str, energies: [f64; 2]) -> Self {
        Self { symbol, energies }
    }
}

/// Composition ionique.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ionization {
    /// Électrons par m³.
    pub electrons: f64,
    /// Parts des atomes neutres, une fois et deux fois ionisés.
    pub shares: [f64; 3],
}

/// Équilibre de `atoms` atomes par m³ à `temperature` eV.
pub fn ionization(element: Element, atoms: f64, temperature: f64) -> Ionization {
    // 2 (2π mₑ e / h²)^{3/2} : 6,04e27 m⁻³ à 1 eV.
    let scale = 6.037e27 * temperature.powf(1.5);
    let ratios = element.energies.map(|x| {
        if x.is_finite() {
            scale * (-x / temperature).exp()
        } else {
            0.0
        }
    });
    let shares = |electrons: f64| {
        let first = ratios[0] / electrons;
        let second = first * ratios[1] / electrons;
        let total = 1.0 + first + second;
        [1.0 / total, first / total, second / total]
    };
    // La neutralité `nₑ = n (s₁ + 2 s₂)`, par dichotomie sur le logarithme.
    let (mut low, mut high) = (1e-30_f64, 2.0 * atoms);
    for _ in 0..200 {
        let middle = (low * high).sqrt();
        let s = shares(middle);
        if atoms * (s[1] + 2.0 * s[2]) > middle {
            low = middle;
        } else {
            high = middle;
        }
    }
    let electrons = (low * high).sqrt();
    Ionization {
        electrons,
        shares: shares(electrons),
    }
}
