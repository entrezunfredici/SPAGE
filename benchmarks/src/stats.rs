//! Résumé d'une série de temps.

/// Temps en millisecondes. Les percentiles sont au rang le plus proche : toujours
/// une valeur mesurée. Sous 100 pas, le p99 est donc le pire pas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    pub mean: f64,
    pub median: f64,
    pub p95: f64,
    pub p99: f64,
    pub worst: f64,
}

impl Stats {
    /// `None` pour une série vide.
    pub fn of(times: &[f64]) -> Option<Self> {
        let mut sorted = times.to_vec();
        sorted.sort_by(f64::total_cmp);
        let worst = *sorted.last()?;
        let count = sorted.len();
        let rank = |percent: usize| sorted[(percent * count).div_ceil(100).max(1) - 1];
        Some(Self {
            mean: sorted.iter().sum::<f64>() / count as f64,
            median: rank(50),
            p95: rank(95),
            p99: rank(99),
            worst,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percentiles_are_measured_values_at_the_nearest_rank() {
        let times: Vec<f64> = (1..=200).rev().map(f64::from).collect();
        let expected = Stats {
            mean: 100.5,
            median: 100.0,
            p95: 190.0,
            p99: 198.0,
            worst: 200.0,
        };
        assert_eq!(Stats::of(&times), Some(expected));
    }

    #[test]
    fn a_short_series_has_its_worst_step_as_p99() {
        assert_eq!(Stats::of(&[3.0, 1.0]).unwrap().p99, 3.0);
        assert_eq!(Stats::of(&[]), None);
    }
}
