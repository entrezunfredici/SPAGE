//! La scène `sodium` : du lithium ou du sodium dans l'eau. Vitesse, chaleur, dihydrogène, ions
//! et énergie de l'explosion viennent de `physics-chemistry` ; la course de la bille, la
//! flamme et les gouttes sont un dessin. Le délai de l'explosion suit des essais publiés.

use engine_core::{DQuat, DVec3};
use physics_chemistry::{AlkaliMetal, MetalInWater, Reaction, Species};

use super::{Drawn, Mesh, Visual};

/// Essais : métal, masses de métal et d'eau (kg), et lithium versé fondu à 450 °C.
const TRIALS: [(AlkaliMetal, f64, f64, bool); 4] = [
    (AlkaliMetal::Sodium, 1e-3, 1.0, false),
    (AlkaliMetal::Sodium, 0.1, 20.0, false),
    (AlkaliMetal::Lithium, 1e-3, 1.0, false),
    (AlkaliMetal::Lithium, 0.1, 20.0, true),
];
const MOLTEN: f64 = 450.0;
/// Vitesse d'une goutte de lithium fondu, au milieu des mesures (10 à 50 mol/(m²·s)).
const MOLTEN_RATE: f64 = 30.0;
/// Temps (s) avant que le métal fondu n'explose, pour le voir tomber : choix de dessin.
const FALL: f64 = 1.0;
/// Eau : température de départ, crans et bornes, en °C.
const COOL: i32 = 20;
const NOTCH: i32 = 5;
const WATERS: [i32; 2] = [5, 60];
const ZERO: f64 = 273.15;
/// Bac : centre et demi-côtés ; hauteur de l'eau (m).
const TRAY: DVec3 = DVec3::new(0.0, -2.0, 0.14);
const HALF: DVec3 = DVec3::new(0.70, 0.45, 0.14);
const LEVEL: f64 = 0.20;
/// Durée du dessin de l'explosion, en s, et gouttes projetées.
const SHOWN: f64 = 1.2;
const DROPS: usize = 40;
const BUBBLES: usize = 14;

pub struct Bath {
    trial: usize,
    metal: AlkaliMetal,
    /// Eau au départ, en °C.
    celsius: i32,
    drop: MetalInWater,
    /// Temps du dessin, en s.
    age: f64,
    /// Instant du dessin où la bille a explosé.
    exploded: Option<f64>,
    /// Lieu et énergie (J) d'une explosion que la scène n'a pas encore lancée.
    blast: Option<(DVec3, f64)>,
}

impl Bath {
    pub fn new() -> Self {
        Self::filled(0, COOL)
    }

    fn filled(trial: usize, celsius: i32) -> Self {
        let kelvin = ZERO + f64::from(celsius);
        let (metal, mass, water, molten) = TRIALS[trial];
        let mut drop = MetalInWater::new(metal, mass, water, kelvin);
        if molten {
            drop = drop.and_then(|drop| drop.with_rate(MOLTEN_RATE));
        }
        Self {
            trial,
            metal,
            celsius,
            drop: drop.expect("peu de métal dans beaucoup d'eau liquide"),
            age: 0.0,
            exploded: None,
            blast: None,
        }
    }

    /// Change d'essai, et la température de l'eau en crans : l'essai recommence.
    pub fn adjust(&mut self, next: i32, warmer: i32) {
        let trial = (self.trial as i32 + next).rem_euclid(TRIALS.len() as i32) as usize;
        let [low, high] = WATERS;
        *self = Self::filled(trial, (self.celsius + warmer * NOTCH).clamp(low, high));
    }

    /// Secondes calculées par seconde de jeu.
    fn speed(&self) -> f64 {
        if self.metal == AlkaliMetal::Lithium && !self.molten() {
            60.0
        } else {
            1.0
        }
    }

    fn delay(&self) -> Option<f64> {
        let water = ZERO + f64::from(self.celsius);
        let (metal, mass, _, molten) = TRIALS[self.trial];
        if molten {
            (metal.plunged_explosion_delay(ZERO + MOLTEN, water)).map(|delay| delay + FALL)
        } else if mass > 1e-3 {
            metal.plunged_explosion_delay(water, water)
        } else {
            metal.explosion_delay(water)
        }
    }

    fn molten(&self) -> bool {
        TRIALS[self.trial].3
    }

    /// Masse de métal qui reste, en kg.
    fn left(&self) -> f64 {
        let [metal, _] = self.metal.compounds();
        (TRIALS[self.trial].1 - self.drop.consumed() * metal.molar_mass()).max(0.0)
    }

    /// Grossissement de la bille à l'écran.
    fn larger(&self) -> f64 {
        if TRIALS[self.trial].1 > 1e-3 {
            3.0
        } else {
            12.0
        }
    }

    /// Lieu et énergie (J) de l'explosion qui vient d'avoir lieu.
    pub fn take_blast(&mut self) -> Option<(DVec3, f64)> {
        self.blast.take()
    }

    pub fn step(&mut self, time: f64) {
        self.age += time;
        if self.exploded.is_some() || self.drop.radius() == 0.0 {
            return;
        }
        (self.drop.advance(self.speed() * time)).expect("durée strictement positive");
        if self.delay().is_some_and(|delay| self.drop.time() >= delay) {
            self.exploded = Some(self.age);
            let engaged = self.metal.engaged(self.left());
            self.blast = Some((self.place(), self.metal.blast_energy(engaged)));
        }
    }

    /// Le bac.
    pub fn walls() -> [(DVec3, DVec3); 1] {
        [(TRAY, HALF)]
    }

    pub fn lines(&self) -> Vec<String> {
        let (name, molten) = match self.metal {
            AlkaliMetal::Lithium if self.molten() => ("LITHIUM FONDU A 450 C", "ELLE N A PAS 30 C"),
            AlkaliMetal::Lithium => ("LITHIUM", "IL RESTE SOLIDE, SON GAZ NE S ENFLAMME PAS"),
            AlkaliMetal::Sodium => ("SODIUM", "IL FOND ET GLISSE, SON GAZ BRULE EN JAUNE"),
        };
        let (_, mass, water, _) = TRIALS[self.trial];
        let blast = 1e-3 * self.metal.blast_energy(self.metal.engaged(self.left()));
        let flame = (Reaction::combustion(Species::hydrogen())).map_or(0.0, |r| r.heat(298.15));
        let burned = match self.metal {
            AlkaliMetal::Lithium => 0.0,
            AlkaliMetal::Sodium => flame * self.drop.hydrogen(),
        };
        let state = if self.exploded.is_some() {
            format!("EXPLOSION: SOUFFLE DE {blast:.1} KJ AU PLUS, LE RESTE EST PROJETE")
        } else if self.drop.radius() == 0.0 {
            "TOUT LE METAL A REAGI".into()
        } else if let Some(delay) = self.delay() {
            format!("EXPLOSION VERS {delay:.1} S D APRES LES ESSAIS (TRES DISPERSES)")
        } else {
            format!("PAS D EXPLOSION DANS CETTE EAU: {molten}")
        };
        vec![
            format!(
                "{:.0} G DE {name} DANS {water:.0} L D EAU   (FLECHES GAUCHE ET DROITE)",
                1e3 * mass
            ),
            format!(
                "EAU AU DEPART: {} C (FLECHES HAUT ET BAS)   MAINTENANT: {:.1} C",
                self.celsius,
                self.drop.water_temperature() - ZERO
            ),
            format!(
                "REACTION: {}",
                self.metal.reaction().equation().to_uppercase()
            ),
            format!(
                "RESTE: {:.3} G   DIHYDROGENE: {:.0} ML A 25 C   HYDROXYDE: {:.4} MOL/L",
                1e3 * self.left(),
                // Volume molaire d'un gaz parfait à 25 °C sous 1 bar.
                24.79e3 * self.drop.hydrogen(),
                self.drop.hydroxide()
            ),
            format!(
                "CHALEUR DE LA REACTION: {:.2} KJ   DU GAZ QUI BRULE: {:.2} KJ",
                1e-3 * self.drop.heat(),
                1e-3 * burned
            ),
            state,
            format!(
                "TEMPS CALCULE: {:.1} S (X{:.0})   BILLE GROSSIE {:.0} FOIS",
                self.drop.time(),
                self.speed(),
                self.larger()
            ),
            "ROSE: INDICATEUR COLORE DES IONS HYDROXYDE".into(),
        ]
    }

    /// Place de la bille, qui court sur l'eau si elle a fondu.
    fn place(&self) -> DVec3 {
        let pace = match self.metal {
            AlkaliMetal::Lithium => 0.25,
            AlkaliMetal::Sodium => 1.6,
        };
        let at = pace * self.age;
        TRAY.with_z(LEVEL)
            + DVec3::new(
                0.45 * (0.9 * at).sin() * (0.37 * at).cos(),
                0.25 * (1.3 * at).sin(),
                0.0,
            )
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let body = |position, scale, color, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Sphere,
                scale,
                color,
                opacity,
                material: None,
            },
        };
        let cube = |position, scale, color, opacity| {
            let mut drawn = body(position, scale, color, opacity);
            drawn.visual.mesh = Mesh::Cube;
            drawn
        };
        let pink = (self.drop.hydroxide() / 0.02).clamp(0.0, 1.0) as f32;
        let [clear, dyed] = [[0.62, 0.80, 0.88], [0.90, 0.20, 0.55]];
        let water = std::array::from_fn(|k| clear[k] + pink * (dyed[k] - clear[k]));
        let mut drawn = vec![
            cube(
                TRAY.with_z(0.5 * LEVEL + 0.004),
                DVec3::new(HALF.x - 0.012, HALF.y - 0.012, 0.5 * LEVEL),
                water,
                0.55,
            ),
            cube(TRAY, HALF, [0.85, 0.92, 0.95], 0.12),
        ];
        let place = self.place();
        // Angle d'or : des directions bien réparties sans hasard.
        let turn = |k: usize| 2.399_963 * k as f64;
        if let Some(start) = self.exploded {
            let since = self.age - start;
            if since < SHOWN {
                let fade = (1.0 - since / SHOWN) as f32;
                if since < 0.25 {
                    let flash = DVec3::splat(0.08 + 1.6 * since);
                    drawn.push(body(place, flash, [1.0, 0.85, 0.35], 0.8 * fade));
                }
                drawn.extend((0..DROPS).map(|k| {
                    let lift = 0.3 + 0.7 * ((k * 7 % DROPS) as f64 / DROPS as f64);
                    let aside = (1.0 - lift * lift).max(0.0).sqrt();
                    let speed =
                        2.2 * DVec3::new(aside * turn(k).cos(), aside * turn(k).sin(), 2.0 * lift);
                    let at = place + speed * since - DVec3::Z * 4.905 * since * since;
                    let at = at.with_z(at.z.max(0.02));
                    body(at, DVec3::splat(0.018), [1.0, 0.65, 0.15], 1.0)
                }));
            }
            return drawn;
        }
        let radius = self.larger() * self.drop.radius();
        if radius < 1e-4 {
            return drawn;
        }
        let silver = [0.82, 0.83, 0.86];
        drawn.push(body(
            place + DVec3::Z * 0.4 * radius,
            DVec3::splat(radius),
            silver,
            1.0,
        ));
        drawn.extend((0..BUBBLES).map(|k| {
            let life = (1.7 * self.age + 0.618 * k as f64).fract();
            let away = radius * (1.0 + 0.9 * life);
            let at = place + away * DVec3::new(turn(k).cos(), turn(k).sin(), 0.0);
            let size = DVec3::splat(0.012 * (1.0 - 0.6 * life));
            body(at + DVec3::Z * 0.004, size, [0.95, 0.97, 1.0], 0.6)
        }));
        if self.metal == AlkaliMetal::Sodium {
            for (k, (size, color, opacity)) in [
                (1.0, [1.0, 0.55, 0.10], 0.35),
                (0.6, [1.0, 0.85, 0.35], 0.6),
            ]
            .into_iter()
            .enumerate()
            {
                let waver = 1.0 + 0.12 * (17.0 * self.age + 2.0 * k as f64).sin();
                let tall = 2.6 * radius * size * waver;
                drawn.push(body(
                    place + DVec3::Z * (radius + 0.7 * tall),
                    DVec3::new(0.9 * radius * size, 0.9 * radius * size, tall),
                    color,
                    opacity,
                ));
            }
        }
        drawn
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_trial_ends_as_observed() {
        for (trial, (metal, mass, _, molten)) in TRIALS.into_iter().enumerate() {
            for celsius in (WATERS[0]..=WATERS[1]).step_by(NOTCH as usize) {
                let mut bath = Bath::filled(trial, celsius);
                for _ in 0..8000 {
                    bath.step(0.1);
                    assert_eq!(bath.lines().len(), 8);
                    assert!(
                        (bath.drawn().iter()).all(|d| {
                            d.position.is_finite() && d.visual.scale.min_element() > 0.0
                        })
                    );
                }
                let explodes = match metal {
                    AlkaliMetal::Sodium => celsius > if mass > 1e-3 { 14 } else { 27 },
                    AlkaliMetal::Lithium => molten && celsius > 30,
                };
                assert_eq!(bath.take_blast().is_some_and(|(_, e)| e > 100.0), explodes);
                assert_eq!(
                    bath.exploded.is_some(),
                    explodes,
                    "{metal:?} à {celsius} °C"
                );
                assert!(
                    explodes || bath.drop.radius() == 0.0,
                    "{metal:?} à {celsius} °C"
                );
            }
        }
    }

    #[test]
    fn arrows_start_a_new_trial() {
        let mut bath = Bath::new();
        bath.step(1.0);
        bath.adjust(2, 0);
        assert_eq!((bath.metal, bath.age), (AlkaliMetal::Lithium, 0.0));
        bath.adjust(-2, 100);
        assert_eq!((bath.metal, bath.celsius), (AlkaliMetal::Sodium, WATERS[1]));
    }
}
