//! Un morceau de matière radioactive : combien de noyaux de chaque sorte.

use crate::data::NUCLIDES;
use crate::{DALTON, KEV, Nuclide, chain};

/// Contenu radioactif d'un morceau de matière.
#[derive(Debug, Clone, PartialEq)]
pub struct Sample {
    atoms: Vec<f64>,
}

impl Sample {
    /// `mass` kg d'un seul noyau, sans aucun descendant. `None` si le noyau est
    /// inconnu ou la masse refusée.
    pub fn pure(name: &str, mass: f64) -> Option<Self> {
        Self::mixed(&[(name, 1.0)], 1.0, mass)
    }

    /// `mass` kg d'un élément (symbole chimique) fraîchement purifié : sa
    /// composition naturelle, ou son isotope usuel s'il n'en a pas. `None` pour
    /// les éléments tenus pour stables.
    pub fn element(symbol: &str, mass: f64) -> Option<Self> {
        // Abondances naturelles (parts d'atomes) des évaluations de la table ;
        // le reste du potassium et du thorium est stable ou négligé.
        let (parts, total): (&[(&str, f64)], f64) = match symbol {
            "K" => (&[("K-40", 0.000_117)], 39.0983 / 39.964),
            "U" => (
                &[
                    ("U-238", 0.992_742),
                    ("U-235", 0.007_204),
                    ("U-234", 0.000_054),
                ],
                1.0,
            ),
            "Tc" => (&[("TC-99", 1.0)], 1.0),
            "Pm" => (&[("PM-147", 1.0)], 1.0),
            "Po" => (&[("PO-210", 1.0)], 1.0),
            "Ra" => (&[("RA-226", 1.0)], 1.0),
            "Ac" => (&[("AC-227", 1.0)], 1.0),
            "Th" => (&[("TH-232", 1.0)], 1.0),
            "Pa" => (&[("PA-231", 1.0)], 1.0),
            "Np" => (&[("NP-237", 1.0)], 1.0),
            "Pu" => (&[("PU-239", 1.0)], 1.0),
            "Am" => (&[("AM-241", 1.0)], 1.0),
            "Cm" => (&[("CM-244", 1.0)], 1.0),
            "Bk" => (&[("BK-249", 1.0)], 1.0),
            "Cf" => (&[("CF-252", 1.0)], 1.0),
            "Es" => (&[("ES-253", 1.0)], 1.0),
            _ => return None,
        };
        Self::mixed(parts, total, mass)
    }

    /// `parts` : noyaux et parts d’atomes. La masse moyenne d’un atome du mélange est
    /// celle du premier noyau multipliée par `total`.
    fn mixed(parts: &[(&str, f64)], total: f64, mass: f64) -> Option<Self> {
        if !(mass > 0.0 && mass.is_finite()) {
            return None;
        }
        let mean = total * Nuclide::named(parts[0].0)?.atomic_mass * DALTON;
        let mut atoms = vec![0.0; NUCLIDES.len()];
        for &(name, share) in parts {
            let rank = NUCLIDES.iter().position(|n| n.name == name)?;
            atoms[rank] = share * mass / mean;
        }
        Some(Self { atoms })
    }

    /// Rien de radioactif.
    pub fn empty() -> Self {
        Self {
            atoms: vec![0.0; NUCLIDES.len()],
        }
    }

    /// Ajoute `atoms` noyaux de cette sorte (activation). Un noyau hors de la table
    /// ou un nombre refusé sont ignorés.
    pub fn add(&mut self, name: &str, atoms: f64) {
        if let Some(rank) = NUCLIDES.iter().position(|n| n.name == name)
            && atoms > 0.0
            && atoms.is_finite()
        {
            self.atoms[rank] += atoms;
        }
    }

    /// Laisse passer `seconds`. Une durée négative ou non finie est ignorée.
    pub fn age(&mut self, seconds: f64) {
        if seconds > 0.0 && seconds.is_finite() {
            chain::evolve(&mut self.atoms, seconds);
        }
    }

    /// Ne garde que la part `share` de la matière : un morceau retiré.
    pub fn keep(&mut self, share: f64) {
        let share = share.clamp(0.0, 1.0);
        self.atoms.iter_mut().for_each(|n| *n *= share);
    }

    fn present(&self) -> impl Iterator<Item = (&'static Nuclide, f64)> {
        (NUCLIDES.iter().zip(&self.atoms))
            .filter(|(_, n)| **n > 0.0)
            .map(|(nuclide, &n)| (nuclide, n))
    }

    /// Nombre de noyaux de cette sorte.
    pub fn atoms(&self, name: &str) -> f64 {
        (self.present().find(|(n, _)| n.name == name)).map_or(0.0, |(_, n)| n)
    }

    /// Désintégrations par seconde de ce noyau, en Bq.
    pub fn activity_of(&self, name: &str) -> f64 {
        (self.present().find(|(n, _)| n.name == name))
            .map_or(0.0, |(nuclide, n)| n * nuclide.decay_constant())
    }

    /// Activité totale, descendants compris, en Bq.
    pub fn activity(&self) -> f64 {
        (self.present())
            .map(|(nuclide, n)| n * nuclide.decay_constant())
            .sum()
    }

    /// Chaleur laissée dans la matière si elle arrête tout (les neutrinos
    /// s'échappent), en W.
    pub fn heat(&self) -> f64 {
        (self.present())
            .map(|(x, n)| n * x.decay_constant() * (x.alpha + x.beta + x.electron + x.photon))
            .sum::<f64>()
            * KEV
    }

    /// Photons émis : `(keV, par seconde)`.
    pub fn photons(&self) -> Vec<(f64, f64)> {
        (self.present())
            .flat_map(|(nuclide, n)| {
                let activity = n * nuclide.decay_constant();
                (nuclide.lines.iter()).map(move |&(energy, share)| (energy, share * activity))
            })
            .filter(|(_, rate)| *rate > 0.0)
            .collect()
    }

    /// Plus grande énergie des bêta des noyaux qui font au moins un millième de
    /// l'activité, en keV.
    pub fn beta_endpoint(&self) -> f64 {
        let least = 1e-3 * self.activity();
        (self.present())
            .filter(|(x, n)| n * x.decay_constant() > least)
            .map(|(x, _)| x.beta_endpoint)
            .fold(0.0, f64::max)
    }
}
