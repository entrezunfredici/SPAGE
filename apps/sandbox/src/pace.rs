//! Taille de l'image réglée sur la puissance de la machine : l'image rétrécit quand la
//! carte graphique ne suit pas, et regrossit quand elle a de la marge.

/// Tailles de l'image calculée, en part de la fenêtre.
const SCALES: [f64; 5] = [1.0, 0.75, 0.5, 0.35, 0.25];
/// Images entre deux changements de taille.
const PATIENCE: u32 = 20;
/// Durée, en ms, au-delà de laquelle l'image rétrécit sans attendre. À la deuxième
/// image de suite, le double de la durée visée suffit.
const STUCK: f64 = 200.0;
/// Une réduction doit gagner au moins cette part du temps de calcul...
const USEFUL: f64 = 0.1;
/// ... sinon la taille est rendue, et gardée pendant ce nombre d'images mesurées.
const REST: u32 = 600;
/// Une carte à l'aise n'est mesurée qu'une image sur tant : mesurer, c'est l'attendre.
const SAMPLE: u32 = 8;

pub struct Pace {
    /// Rang dans [`SCALES`] ; fixe si `steady`.
    scale: usize,
    steady: bool,
    /// Rang de la plus petite taille permise.
    smallest: usize,
    /// Durée de calcul visée par image, en ms : regrossit en dessous de la première,
    /// rétrécit au-delà de la seconde.
    aim: (f64, f64),
    /// Images mesurées depuis le dernier changement de taille.
    since: u32,
    /// Durée moyenne d'un calcul, en ms ; nulle avant le premier.
    average: f64,
    /// Durée du dernier calcul, en ms.
    last: f64,
    /// Rendre la taille si la réduire n'a servi à rien.
    doubtful: bool,
    /// Taille et durée d'avant la réduction en cours d'essai.
    tried: Option<(usize, f64)>,
    /// Images mesurées avant de pouvoir de nouveau réduire.
    rest: u32,
    /// Images passées sans mesure.
    skipped: u32,
}

impl Pace {
    fn new(scale: usize, smallest: usize, aim: (f64, f64)) -> Self {
        Self {
            scale,
            steady: false,
            smallest,
            aim,
            since: 0,
            average: 0.0,
            last: 0.0,
            doubtful: false,
            tried: None,
            rest: 0,
            skipped: 0,
        }
    }

    /// Lumière en direct : son coût suit le nombre de pixels.
    pub fn live() -> Self {
        Self::new(2, SCALES.len() - 1, (18.0, 28.0))
    }

    /// Affichage ordinaire, à 60 images par seconde. Il peut être lent à cause du
    /// nombre de pièces et non des pixels : réduire l'image ne servirait à rien.
    pub fn ordinary() -> Self {
        Self {
            doubtful: true,
            ..Self::new(0, 2, (8.0, 14.0))
        }
    }

    /// Toujours à la taille de la fenêtre.
    #[cfg(test)]
    pub fn fixed() -> Self {
        Self {
            steady: true,
            ..Self::new(0, 0, (0.0, f64::INFINITY))
        }
    }

    /// Côté de l'image, en part de celui de la fenêtre.
    pub fn part(&self) -> f64 {
        SCALES[self.scale]
    }

    /// Durée moyenne d'un calcul, en ms.
    pub fn average(&self) -> f64 {
        self.average
    }

    /// Taille de l'image pour cette fenêtre.
    pub fn size(&self, (width, height): (u32, u32)) -> (u32, u32) {
        let part = |length: u32| ((f64::from(length) * self.part()) as u32).max(1);
        (part(width), part(height))
    }

    /// Vrai si la prochaine image doit être mesurée.
    pub fn due(&mut self) -> bool {
        self.skipped += 1;
        let due = self.last == 0.0 || self.last > self.aim.0 || self.skipped >= SAMPLE;
        if due {
            self.skipped = 0;
        }
        due
    }

    /// Choisit la taille de la prochaine image d'après la durée de ce calcul, en ms.
    pub fn adapt(&mut self, time: f64) {
        // La première image prépare aussi la carte : elle ne dit rien des suivantes.
        let first = self.average == 0.0;
        self.average = if first {
            time
        } else {
            0.9 * self.average + 0.1 * time
        };
        let least = time.min(std::mem::replace(&mut self.last, time));
        self.since += 1;
        self.rest = self.rest.saturating_sub(1);
        if self.steady || first {
            return;
        }
        if let Some((scale, before)) = self.tried.filter(|_| self.since >= PATIENCE) {
            self.tried = None;
            if self.average > (1.0 - USEFUL) * before {
                (self.scale, self.since, self.rest) = (scale, 0, REST);
                return;
            }
        }
        // Le temps de calcul suit à peu près le nombre de pixels.
        let area = |scale: usize| SCALES[scale].powi(2);
        let (fastest, slowest) = self.aim;
        let shrinks = self.scale < self.smallest && self.rest == 0;
        let next = if shrinks && (time > STUCK || least > 2.0 * slowest) {
            // Attendre [`PATIENCE`] images prendrait des secondes : droit à la taille
            // qui devrait suffire.
            self.average = time;
            (self.scale + 1..self.smallest)
                .find(|&scale| time * area(scale) / area(self.scale) <= slowest)
                .unwrap_or(self.smallest)
        } else if self.since < PATIENCE {
            return;
        } else if shrinks && self.average > slowest {
            self.scale + 1
        } else if self.scale > 0 && self.average * area(self.scale - 1) / area(self.scale) < fastest
        {
            self.scale - 1
        } else {
            return;
        };
        if self.doubtful && next > self.scale {
            // La plus grande taille et la plus longue durée de l'essai en cours.
            self.tried = self.tried.or(Some((self.scale, self.average)));
        }
        let ratio = area(next) / area(self.scale);
        self.average *= ratio;
        self.last *= ratio;
        self.scale = next;
        self.since = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_image_shrinks_when_slow_and_settles() {
        let mut pace = Pace {
            scale: 0,
            ..Pace::live()
        };
        // Une carte où l'image entière prend 100 ms, puis 10 ms.
        for (full, expected) in [(100.0, 2), (10.0, 0)] {
            let mut last = 0;
            for frame in 0..600 {
                let before = pace.scale;
                pace.adapt(full * SCALES[pace.scale].powi(2));
                if pace.scale != before {
                    last = frame;
                }
            }
            assert_eq!(pace.scale, expected);
            assert!(last < 200, "encore instable à l'image {last}");
        }
    }

    #[test]
    fn a_very_slow_image_shrinks_at_once_and_a_single_hiccup_does_not() {
        // 1,8 s par image à mi-taille : partie jouée le 26 décembre 2026.
        let mut pace = Pace::live();
        pace.adapt(1800.0);
        assert_eq!(pace.scale, 2, "la première image ne compte pas");
        pace.adapt(1800.0);
        assert_eq!(pace.scale, SCALES.len() - 1);
        // 60 ms : une image seule est un à-coup, deux de suite non.
        let mut pace = Pace {
            scale: 0,
            ..Pace::live()
        };
        for time in [20.0, 20.0, 60.0, 20.0, 60.0] {
            pace.adapt(time);
            assert_eq!(pace.scale, 0);
        }
        pace.adapt(60.0);
        assert_eq!(pace.scale, 2, "60 ms à 56 % puis 25 % des pixels");
    }

    /// Joue des images de cette durée ; retourne la taille finale et la plus petite.
    fn play(pace: &mut Pace, images: u32, time: impl Fn(f64) -> f64) -> (f64, f64) {
        let mut least = pace.part();
        for _ in 0..images {
            if pace.due() {
                pace.adapt(time(pace.part()));
            }
            least = least.min(pace.part());
        }
        (pace.part(), least)
    }

    #[test]
    fn the_ordinary_image_follows_the_power_of_the_machine() {
        // Une machine rapide garde la taille entière.
        assert_eq!(
            play(&mut Pace::ordinary(), 2000, |_| 3.6),
            (1.0, 1.0),
            "rapide"
        );
        // Une carte lente, au coût proportionnel aux pixels, rétrécit et y reste ;
        // puis la scène s'allège.
        let mut pace = Pace::ordinary();
        assert_eq!(play(&mut pace, 2000, |part| 24.0 * part * part).0, 0.75);
        assert_eq!(play(&mut pace, 2000, |part| 4.0 * part * part).0, 1.0);
    }

    #[test]
    fn an_image_that_shrinks_for_nothing_grows_back() {
        // 40 ms dues au nombre de pièces, quelle que soit la taille.
        let mut pace = Pace::ordinary();
        let (_, least) = play(&mut pace, 100, |_| 40.0);
        assert!(least < 1.0, "réduire doit être essayé");
        assert_eq!(play(&mut pace, 400, |_| 40.0), (1.0, 1.0));
    }
}
