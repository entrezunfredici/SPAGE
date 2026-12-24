//! Grandeur qui dépend de la longueur d'onde.

use crate::OpticsError;

/// Grandeur fonction de la longueur d'onde dans le vide : indice, coefficient
/// d'absorption, part réfléchie. Hors de son domaine, elle garde la valeur du bord.
#[derive(Debug, Clone, PartialEq)]
pub struct Spectral(Kind);

#[derive(Debug, Clone, PartialEq)]
enum Kind {
    Constant(f64),
    Table(Vec<(f64, f64)>),
    /// `n² = 1 + Σ B λ² / (λ² − C)`, `λ` en µm.
    Sellmeier {
        terms: Vec<(f64, f64)>,
        range: (f64, f64),
    },
}

const MICRO: f64 = 1e-6;

impl Spectral {
    /// Même valeur à toute longueur d'onde.
    pub fn constant(value: f64) -> Self {
        Self(Kind::Constant(value))
    }

    /// Table `(longueur d'onde en m, valeur)`, affine entre deux lignes ;
    /// longueurs d'onde strictement croissantes.
    pub fn table(rows: Vec<(f64, f64)>) -> Result<Self, OpticsError> {
        let ordered = rows.windows(2).all(|pair| pair[0].0 < pair[1].0);
        let finite = rows.iter().all(|(l, v)| l.is_finite() && v.is_finite());
        if rows.is_empty() || !ordered || !finite || rows[0].0 <= 0.0 {
            return Err(OpticsError::InvalidProperty(
                "table finie, non vide, à longueurs d'onde positives croissantes",
            ));
        }
        Ok(Self(Kind::Table(rows)))
    }

    /// Indice par la formule de Sellmeier `n² = 1 + Σ B λ² / (λ² − C)`. `terms` :
    /// couples `(B, C)`, `C` en µm² ; `range` : domaine de validité, en m.
    pub fn sellmeier(terms: Vec<(f64, f64)>, range: (f64, f64)) -> Result<Self, OpticsError> {
        let (low, high) = (range.0 / MICRO, range.1 / MICRO);
        // Entre deux pôles, n² décroît avec λ : le contrôler au plus grand λ suffit.
        let valid = low > 0.0
            && low < high
            && high.is_finite()
            && terms.iter().all(|&(b, c)| {
                b.is_finite() && b >= 0.0 && c >= 0.0 && !(low * low..=high * high).contains(&c)
            })
            && squared_index(&terms, high) > 0.0;
        if !valid {
            return Err(OpticsError::InvalidProperty(
                "coefficients de Sellmeier donnant un indice réel sur leur domaine",
            ));
        }
        Ok(Self(Kind::Sellmeier { terms, range }))
    }

    /// Indice du verre N-BK7 par rapport à l'air (catalogue SCHOTT 2017), de 0,3 à
    /// 2,5 µm.
    pub fn bk7_index() -> Self {
        Self(Kind::Sellmeier {
            terms: vec![
                (1.03961212, 0.00600069867),
                (0.231792344, 0.0200179144),
                (1.01046945, 103.560653),
            ],
            range: (0.3e-6, 2.5e-6),
        })
    }

    /// Indice de l'eau distillée à 20 °C par rapport au vide (Daimon et Masumura
    /// 2007), de 0,182 à 1,129 µm.
    pub fn water_index() -> Self {
        Self(Kind::Sellmeier {
            terms: vec![
                (5.684027565e-1, 5.101829712e-3),
                (1.726177391e-1, 1.821153936e-2),
                (2.086189578e-2, 2.620722293e-2),
                (1.130748688e-1, 1.069792721e1),
            ],
            range: (0.182e-6, 1.129e-6),
        })
    }

    /// Valeur à la longueur d'onde `wavelength` (m).
    pub fn at(&self, wavelength: f64) -> f64 {
        match &self.0 {
            Kind::Constant(value) => *value,
            Kind::Table(rows) => {
                let after = rows.partition_point(|row| row.0 <= wavelength);
                if after == 0 {
                    return rows[0].1;
                }
                let (l0, v0) = rows[after - 1];
                rows.get(after).map_or(v0, |&(l1, v1)| {
                    v0 + (v1 - v0) * (wavelength - l0) / (l1 - l0)
                })
            }
            Kind::Sellmeier { terms, range } => {
                squared_index(terms, wavelength.clamp(range.0, range.1) / MICRO).sqrt()
            }
        }
    }

    /// Vrai si toutes les valeurs prises vérifient `test`, supposé vrai sur un
    /// intervalle : les extrêmes suffisent.
    pub(crate) fn all(&self, test: impl Fn(f64) -> bool) -> bool {
        match &self.0 {
            Kind::Constant(value) => test(*value),
            Kind::Table(rows) => rows.iter().all(|row| test(row.1)),
            Kind::Sellmeier { range, .. } => test(self.at(range.0)) && test(self.at(range.1)),
        }
    }
}

fn squared_index(terms: &[(f64, f64)], microns: f64) -> f64 {
    let square = microns * microns;
    1.0 + terms
        .iter()
        .map(|(b, c)| b * square / (square - c))
        .sum::<f64>()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalogue_indices_match_their_published_values() {
        // N-BK7 : n_d = 1,5168, nombre d'Abbe 64,17 ; eau à 20 °C : 1,3330 (raie D)
        // par rapport à l'air, d'indice 1,00027, donc 1,3334 par rapport au vide.
        let glass = Spectral::bk7_index();
        let [d, f, c] = [587.5618e-9, 486.1327e-9, 656.2725e-9].map(|l| glass.at(l));
        assert!((d - 1.5168).abs() < 5e-6);
        assert!(((d - 1.0) / (f - c) - 64.17).abs() < 0.01);
        assert!((Spectral::water_index().at(589.3e-9) - 1.3330 * 1.00027).abs() < 1e-4);
    }

    #[test]
    fn tables_interpolate_and_hold_their_ends() {
        let table = Spectral::table(vec![(1.0, 2.0), (3.0, 6.0)]).unwrap();
        assert_eq!(
            [0.5, 1.0, 2.0, 3.0, 9.0].map(|l| table.at(l)),
            [2.0, 2.0, 4.0, 6.0, 6.0]
        );
    }

    #[test]
    fn invalid_spectra_are_refused() {
        assert!(Spectral::table(vec![]).is_err());
        assert!(Spectral::table(vec![(2.0, 1.0), (1.0, 1.0)]).is_err());
        assert!(Spectral::table(vec![(1.0, f64::NAN)]).is_err());
        // Pôle dans le domaine.
        assert!(Spectral::sellmeier(vec![(1.0, 0.25)], (0.4e-6, 0.7e-6)).is_err());
        assert!(Spectral::sellmeier(vec![(1.0, 0.01)], (0.7e-6, 0.4e-6)).is_err());
    }
}
