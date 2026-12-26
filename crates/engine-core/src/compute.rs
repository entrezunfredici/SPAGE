//! Calcul parallèle du moteur : un seul endroit décide quand et comment les
//! boucles des modules physiques se répartissent sur les cœurs de la machine.
//!
//! Les modules physiques décrivent *ce qu'ils calculent* (une valeur par indice,
//! une somme sur des indices) ; [`Compute`] choisit de les exécuter en série ou en
//! parallèle selon la taille du travail et la puissance de la machine.
//!
//! **Déterminisme.** Les résultats ne dépendent ni du nombre de fils ni de leur
//! ordonnancement : [`Compute::map`] range les valeurs par indice, et
//! [`Compute::sum`] additionne par blocs de taille fixe ([`SUM_BLOCK`]) puis les
//! blocs dans l'ordre. Un même calcul donne les mêmes bits avec 1 ou 16 fils.

use std::sync::Arc;

use rayon::prelude::*;

/// Taille des blocs de sommation : fixe, pour que la somme ne dépende pas du
/// nombre de fils.
pub const SUM_BLOCK: usize = 1024;

/// Nombre d'éléments en dessous duquel un calcul reste en série : le coût de
/// répartition dépasserait le gain.
pub const SERIAL_BELOW: usize = 2048;

/// Seuil des sommes (travail par indice très léger, un produit scalaire par
/// exemple) : en dessous, la répartition coûte plus qu'elle ne rapporte.
pub const SERIAL_SUM_BELOW: usize = 32 * 1024;

/// Plus petit paquet d'indices confié à un fil.
const MIN_CHUNK: usize = 512;

/// Politique de calcul : en série, ou en parallèle sur tous les cœurs ou sur un
/// nombre de fils fixé. Se clone à bas coût (le groupe de fils est partagé).
#[derive(Debug, Clone, Default)]
pub struct Compute {
    /// `None` : fils de rayon par défaut (tous les cœurs). `Some` : groupe dédié.
    pool: Option<Arc<rayon::ThreadPool>>,
    serial: bool,
}

impl Compute {
    /// Tous les cœurs de la machine (réglage par défaut).
    pub fn new() -> Self {
        Self::default()
    }

    /// Tout en série : pour les mesures de référence et les tests.
    pub fn serial() -> Self {
        Self {
            pool: None,
            serial: true,
        }
    }

    /// Exactement `threads` fils (`≥ 1`) ; `1` équivaut à [`Self::serial`].
    pub fn with_threads(threads: usize) -> Result<Self, String> {
        if threads == 0 {
            return Err("au moins un fil".to_string());
        }
        if threads == 1 {
            return Ok(Self::serial());
        }
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .map_err(|e| e.to_string())?;
        Ok(Self {
            pool: Some(Arc::new(pool)),
            serial: false,
        })
    }

    /// Nombre de fils utilisés.
    pub fn threads(&self) -> usize {
        if self.serial {
            1
        } else {
            self.pool
                .as_ref()
                .map_or_else(rayon::current_num_threads, |p| p.current_num_threads())
        }
    }

    /// Vrai si un travail de `len` éléments serait réparti sur plusieurs fils :
    /// l'appelant peut alors choisir un autre algorithme, sans surcoût en série.
    pub fn is_parallel(&self, len: usize) -> bool {
        self.parallel_for(len)
    }

    fn parallel_for(&self, len: usize) -> bool {
        self.parallel_from(SERIAL_BELOW, len)
    }

    fn parallel_from(&self, threshold: usize, len: usize) -> bool {
        !self.serial && len >= threshold.max(2) && self.threads() > 1
    }

    /// Exécute `work` depuis un fil du calcul parallèle : ses nombreuses petites
    /// boucles n'ont plus à réveiller les fils une par une. Ne change pas les
    /// résultats.
    pub fn inside<R: Send>(&self, work: impl FnOnce() -> R + Send) -> R {
        if self.threads() <= 1 {
            work()
        } else {
            self.run(work)
        }
    }

    fn run<R: Send>(&self, work: impl FnOnce() -> R + Send) -> R {
        match &self.pool {
            Some(pool) => pool.install(work),
            None => work(),
        }
    }

    /// `[f(0), f(1), …, f(len − 1)]`, rangé par indice.
    pub fn map<T: Send>(&self, len: usize, f: impl Fn(usize) -> T + Sync + Send) -> Vec<T> {
        self.map_from(SERIAL_BELOW, len, f)
    }

    /// Comme [`Self::map`], parallèle dès `threshold` indices : pour un travail
    /// lourd par indice (un écart entre deux formes, un îlot de contacts), où
    /// quelques indices suffisent à amortir la répartition.
    pub fn map_from<T: Send>(
        &self,
        threshold: usize,
        len: usize,
        f: impl Fn(usize) -> T + Sync + Send,
    ) -> Vec<T> {
        if self.parallel_from(threshold, len) {
            self.run(|| {
                (0..len)
                    .into_par_iter()
                    .with_min_len((threshold / 4).clamp(1, MIN_CHUNK))
                    .map(f)
                    .collect()
            })
        } else {
            (0..len).map(f).collect()
        }
    }

    /// Applique `f(indice, élément)` à chaque élément ; les éléments sont
    /// indépendants.
    pub fn for_each_mut<T: Send>(&self, items: &mut [T], f: impl Fn(usize, &mut T) + Sync + Send) {
        self.for_each_mut_from(SERIAL_BELOW, items, f);
    }

    /// Comme [`Self::for_each_mut`], parallèle dès `threshold` éléments (travail
    /// lourd par élément).
    pub fn for_each_mut_from<T: Send>(
        &self,
        threshold: usize,
        items: &mut [T],
        f: impl Fn(usize, &mut T) + Sync + Send,
    ) {
        if self.parallel_from(threshold, items.len()) {
            self.run(|| {
                items
                    .par_iter_mut()
                    .enumerate()
                    .with_min_len((threshold / 4).clamp(1, MIN_CHUNK))
                    .for_each(|(i, item)| f(i, item));
            });
        } else {
            for (i, item) in items.iter_mut().enumerate() {
                f(i, item);
            }
        }
    }

    /// `Σ f(i)` pour `i < len`, par blocs de [`SUM_BLOCK`] : même résultat quel
    /// que soit le nombre de fils (et identique à la somme en série pour
    /// `len ≤ SUM_BLOCK`).
    pub fn sum(&self, len: usize, f: impl Fn(usize) -> f64 + Sync + Send) -> f64 {
        let blocks = len.div_ceil(SUM_BLOCK);
        let block = |b: usize| {
            let end = ((b + 1) * SUM_BLOCK).min(len);
            (b * SUM_BLOCK..end).fold(0.0, |acc, i| acc + f(i))
        };
        if len >= SERIAL_SUM_BELOW && self.parallel_for(len) {
            let partials: Vec<f64> = self.run(|| (0..blocks).into_par_iter().map(block).collect());
            partials.into_iter().fold(0.0, |acc, p| acc + p)
        } else {
            (0..blocks).fold(0.0, |acc, b| acc + block(b))
        }
    }

    /// Exécute `a` et `b`, en parallèle si possible : pour des calculs
    /// indépendants (deux solides, deux îlots).
    pub fn join<A: Send, B: Send>(
        &self,
        a: impl FnOnce() -> A + Send,
        b: impl FnOnce() -> B + Send,
    ) -> (A, B) {
        if self.serial || self.threads() <= 1 {
            (a(), b())
        } else {
            self.run(|| rayon::join(a, b))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn value(i: usize) -> f64 {
        // Valeurs de tailles très différentes : l'ordre de sommation se verrait.
        (i as f64 * 0.37).sin() * 10f64.powi((i % 13) as i32 - 6)
    }

    #[test]
    fn map_keeps_the_index_order() {
        let compute = Compute::with_threads(4).unwrap();
        let out = compute.map(10_000, |i| i * 2);
        assert!(out.iter().enumerate().all(|(i, v)| *v == i * 2));
    }

    #[test]
    fn sum_gives_the_same_bits_with_any_number_of_threads() {
        let len = 50_000;
        let reference = Compute::serial().sum(len, value);
        for threads in [2, 3, 8] {
            let compute = Compute::with_threads(threads).unwrap();
            assert_eq!(compute.sum(len, value).to_bits(), reference.to_bits());
        }
        assert_eq!(
            Compute::new().sum(len, value).to_bits(),
            reference.to_bits()
        );
    }

    #[test]
    fn a_short_sum_equals_the_plain_serial_sum() {
        let plain: f64 = (0..SUM_BLOCK).map(value).sum();
        assert_eq!(
            Compute::new().sum(SUM_BLOCK, value).to_bits(),
            plain.to_bits()
        );
    }

    #[test]
    fn for_each_mut_touches_every_item_once() {
        let compute = Compute::with_threads(4).unwrap();
        let mut items = vec![0usize; 20_000];
        compute.for_each_mut(&mut items, |i, item| *item += i + 1);
        assert!(items.iter().enumerate().all(|(i, v)| *v == i + 1));
    }

    #[test]
    fn join_returns_both_results() {
        let compute = Compute::with_threads(2).unwrap();
        assert_eq!(compute.join(|| 1 + 1, || "b"), (2, "b"));
    }

    #[test]
    fn threads_are_counted_and_zero_is_refused() {
        assert_eq!(Compute::serial().threads(), 1);
        assert_eq!(Compute::with_threads(3).unwrap().threads(), 3);
        assert!(Compute::with_threads(0).is_err());
    }
}
