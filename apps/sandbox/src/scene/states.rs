//! La scène `etats` : cinq substances dans des bocaux, à la température et à la pression
//! choisies. L'état, les parts et la température viennent de `physics-thermal` ; les
//! volumes et les grains de gaz sont un dessin, pas un calcul.

use engine_core::{DQuat, DVec3};
use physics_thermal::{State, Substance};

use super::{Drawn, Mesh, Visual, water};

/// Bocal : demi-côtés (m), et distance entre deux bocaux.
const JAR: DVec3 = DVec3::new(0.27, 0.27, 0.45);
const APART: f64 = 0.75;
/// Épaisseur du verre, en m.
const PANE: f64 = 0.01;
/// Chaleur reçue par kilogramme et par kelvin d'écart, en W/(kg·K) : choisie pour qu'un
/// changement d'état prenne quelques secondes.
const HEATING: f64 = 3000.0;
/// Côté du bloc tout solide, hauteur du tout liquide (m), et grains du tout gaz.
const BLOCK: f64 = 0.30;
const LEVEL: f64 = 0.30;
const GRAINS: usize = 40;
const GRAIN: f64 = 0.03;
/// Températures (K) et pressions (Pa) réglables.
const TEMPERATURES: [f64; 2] = [110.0, 4000.0];
const ATMOSPHERE: f64 = 101_325.0;
/// Crans de pression par décade, et nombre de crans sous et sur 1 atm.
const NOTCHES: f64 = 4.0;
const PRESSURES: [i32; 2] = [-16, 12];

struct Sample {
    substance: Substance,
    name: &'static str,
    /// Enthalpie massique, en J/kg.
    energy: f64,
    solid: [f32; 3],
    liquid: ([f32; 3], f32),
    /// Un métal chaud rougeoie.
    glows: bool,
}

pub struct Samples {
    samples: Vec<Sample>,
    temperature: f64,
    /// Cran de pression, zéro à 1 atm.
    notch: i32,
    /// Avance des grains de gaz, en m.
    drift: f64,
}

impl Samples {
    /// Tout commence à 295 K et 1 atm.
    pub fn new() -> Self {
        let sample = |substance: Substance, name, solid, liquid, glows| Sample {
            energy: (substance.energy(295.0, ATMOSPHERE)).expect("295 K et 1 atm sont permis"),
            substance,
            name,
            solid,
            liquid,
            glows,
        };
        let metal = |substance, name, color| sample(substance, name, color, (color, 1.0), true);
        Self {
            samples: vec![
                sample(
                    Substance::water(),
                    "EAU",
                    [0.80, 0.90, 0.97],
                    ([0.10, 0.38, 0.62], 0.6),
                    false,
                ),
                sample(
                    Substance::carbon_dioxide(),
                    "CO2",
                    [0.95, 0.95, 0.95],
                    ([0.70, 0.82, 0.80], 0.5),
                    false,
                ),
                metal(Substance::iron(), "FER", [0.33, 0.33, 0.36]),
                metal(Substance::aluminium(), "ALUMINIUM", [0.75, 0.77, 0.80]),
                metal(Substance::copper(), "CUIVRE", [0.72, 0.40, 0.24]),
            ],
            temperature: 295.0,
            notch: 0,
            drift: 0.0,
        }
    }

    pub fn pressure(&self) -> f64 {
        ATMOSPHERE * 10f64.powf(f64::from(self.notch) / NOTCHES)
    }

    /// Change la température et la pression choisies, en crans.
    pub fn adjust(&mut self, warmer: i32, tighter: i32) {
        for _ in 0..warmer.abs() {
            // Le même cran dans les deux sens.
            let below = warmer < 0;
            let t = self.temperature;
            let step = match t {
                t if t < 400.0 || (below && t <= 400.0) => 5.0,
                t if t < 1000.0 || (below && t <= 1000.0) => 20.0,
                _ => 50.0,
            };
            let [low, high] = TEMPERATURES;
            self.temperature = (t + if below { -step } else { step }).clamp(low, high);
        }
        let [low, high] = PRESSURES;
        self.notch = (self.notch + tighter).clamp(low, high);
    }

    /// Chaque substance reçoit de la chaleur à la mesure de son écart à la température
    /// choisie. Hors de son domaine de pression, elle attend.
    pub fn step(&mut self, time: f64) {
        let p = self.pressure();
        for sample in &mut self.samples {
            if let Ok(now) = sample.substance.equilibrium(sample.energy, p) {
                sample.energy += HEATING * (self.temperature - now.temperature) * time;
            }
        }
        self.drift += 0.3 * time;
    }

    /// Bocaux : centre et demi-côtés.
    pub fn jars() -> [(DVec3, DVec3); 5] {
        std::array::from_fn(|i| {
            let x = (i as f64 - 2.0) * APART;
            (DVec3::new(x, 0.0, JAR.z), JAR)
        })
    }

    /// Conditions choisies, puis état de chaque substance.
    pub fn lines(&self) -> Vec<String> {
        let (t, p) = (self.temperature, self.pressure());
        let mut lines = vec![
            format!(
                "REGLAGE: {t:.0} K ({:.0} C)   {} BAR   (FLECHES)",
                t - 273.15,
                figure(p / 1e5)
            ),
            "BOCAUX DE GAUCHE A DROITE:".into(),
        ];
        lines.extend(self.samples.iter().map(|sample| {
            let Ok(now) = sample.substance.equilibrium(sample.energy, p) else {
                return format!("{}: PRESSION HORS DU DOMAINE CONNU", sample.name);
            };
            let percent = |share: f64| (100.0 * share).floor();
            let state = if now.solid > 0.0 && now.liquid > 0.0 {
                format!("SOLIDE ET LIQUIDE ({:.0}% FONDU)", percent(now.liquid))
            } else if now.solid > 0.0 && now.gas > 0.0 {
                format!("SOLIDE ET GAZ ({:.0}% SUBLIME)", percent(now.gas))
            } else if now.liquid > 0.0 && now.gas > 0.0 {
                format!("LIQUIDE ET GAZ ({:.0}% VAPEUR)", percent(now.gas))
            } else if now.solid > 0.0 {
                "SOLIDE".into()
            } else if now.liquid > 0.0 {
                "LIQUIDE".into()
            } else if sample.substance.state(now.temperature, p) == Ok(State::Supercritical) {
                "FLUIDE SUPERCRITIQUE".into()
            } else {
                "GAZ".into()
            };
            format!("{}: {state}   {:.0} K", sample.name, now.temperature)
        }));
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let p = self.pressure();
        let body = |position, mesh, scale, color, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh,
                scale,
                color,
                opacity,
                material: None,
            },
        };
        let mut drawn = Vec::new();
        for (sample, (center, half)) in self.samples.iter().zip(Self::jars()) {
            // Quatre vitres et un couvercle : la matière est dans l'air du bocal.
            for a in 0..3 {
                for side in [-1.0, 1.0] {
                    if a == 2 && side < 0.0 {
                        continue;
                    }
                    let mut at = center;
                    at[a] += side * (half[a] - 0.5 * PANE);
                    let mut pane = half;
                    pane[a] = 0.5 * PANE;
                    if a == 1 {
                        pane.x -= PANE;
                    }
                    if a < 2 {
                        pane.z -= 0.5 * PANE;
                        at.z -= 0.5 * PANE;
                    }
                    drawn.push(body(at, Mesh::Cube, pane, [0.8, 0.9, 0.95], 0.10));
                }
            }
            let Ok(now) = sample.substance.equilibrium(sample.energy, p) else {
                continue;
            };
            let glow = sample.glows.then(|| water::glow(now.temperature)).flatten();
            let floor = DVec3::new(center.x, center.y, 0.0);
            // Un peu à l'écart des vitres et du sol, pour ne pas se confondre avec eux.
            let gap = PANE + 0.002;
            if now.solid > 0.0 {
                let side = 0.5 * BLOCK * now.solid.cbrt();
                let at = floor + DVec3::Z * (side + 2.0 * gap);
                let color = glow.unwrap_or(sample.solid);
                drawn.push(body(at, Mesh::Cube, DVec3::splat(side), color, 1.0));
            }
            let level = LEVEL * now.liquid;
            if now.liquid > 0.0 {
                let half = DVec3::new(JAR.x - gap, JAR.y - gap, 0.5 * level);
                let (color, opacity) = sample.liquid;
                let at = floor + DVec3::Z * (half.z + gap);
                drawn.push(body(at, Mesh::Cube, half, glow.unwrap_or(color), opacity));
            }
            let count = (now.gas * GRAINS as f64).ceil() as usize;
            let low = DVec3::new(-JAR.x, -JAR.y, level + 0.02) + GRAIN;
            let high = DVec3::new(JAR.x, JAR.y, 2.0 * JAR.z) - GRAIN;
            let color = glow.unwrap_or([0.55, 0.70, 0.85]);
            drawn.extend((0..count).map(|k| {
                // Chaque grain va et vient à sa propre allure entre les parois.
                let place = |seed: f64, axis: usize| {
                    let start = (k as f64 + 1.0) * seed;
                    let pace = 0.5 + (start * 7.0).fract();
                    let to_and_fro = (start + self.drift * pace / (high - low)[axis]) % 2.0;
                    (1.0 - (to_and_fro - 1.0).abs()) * (high - low)[axis] + low[axis]
                };
                let at = DVec3::new(
                    place(2f64.sqrt(), 0),
                    place(3f64.sqrt(), 1),
                    place(5f64.sqrt(), 2),
                );
                let half = DVec3::splat(0.5 * GRAIN);
                body(floor + at, Mesh::Sphere, half, color, 1.0)
            }));
        }
        drawn
    }
}

/// Nombre à trois chiffres significatifs, sans puissance de dix.
fn figure(x: f64) -> String {
    let digits = (2.0 - x.log10().floor()).max(0.0) as usize;
    format!("{x:.digits$}")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Lignes des substances après `seconds` aux conditions demandées.
    fn settled(temperature: f64, notch: i32, seconds: u32) -> Vec<String> {
        let mut samples = Samples::new();
        (samples.temperature, samples.notch) = (temperature, notch);
        for _ in 0..120 * seconds {
            samples.step(1.0 / 120.0);
        }
        assert!(samples.drawn().len() >= 5);
        samples.lines().split_off(2)
    }

    #[test]
    fn each_substance_takes_the_state_of_the_chosen_conditions() {
        let has = |lines: &[String], states: [&str; 5]| {
            for (line, state) in lines.iter().zip(states) {
                assert!(line.contains(&format!(": {state}  ")), "{line} : {state}");
            }
        };
        let (s, l, g) = ("SOLIDE", "LIQUIDE", "GAZ");
        has(&settled(295.0, 0, 1), [l, g, s, s, s]);
        has(&settled(150.0, 0, 60), [s, s, s, s, s]);
        has(&settled(1500.0, 0, 60), [g, g, s, l, l]);
        has(&settled(2000.0, 0, 60), [g, g, l, l, l]);
        has(&settled(4000.0, 0, 60), [g; 5]);
        // À 56 bar, le CO₂ est liquide à 285 K ; à 0,001 bar, l'eau y est du gaz.
        has(&settled(285.0, 7, 60), [l, l, s, s, s]);
        has(&settled(285.0, -12, 60), [g, g, s, s, s]);
        // À 1000 bar, seules les courbes de l'eau et du CO₂ sont connues.
        let lines = settled(320.0, 12, 60);
        assert!(lines[1].contains("SUPERCRITIQUE"), "{lines:?}");
        assert!(lines[2].contains("HORS DU DOMAINE"), "{lines:?}");
    }

    #[test]
    fn boiling_water_stays_at_its_boiling_temperature() {
        let lines = settled(500.0, 0, 5);
        assert!(
            lines[0].contains("VAPEUR") && lines[0].contains("373 K"),
            "{lines:?}"
        );
    }

    #[test]
    fn the_settings_go_back_by_the_same_steps() {
        let mut samples = Samples::new();
        samples.adjust(60, 3);
        assert!(samples.temperature > 1000.0 && samples.pressure() > 5e5);
        samples.adjust(-60, -3);
        assert_eq!((samples.temperature, samples.notch), (295.0, 0));
        samples.adjust(1000, 100);
        assert_eq!(samples.temperature, TEMPERATURES[1]);
        samples.adjust(-1000, -100);
        assert_eq!(samples.temperature, TEMPERATURES[0]);
        // Aux bouts du réglage, rien n'échoue.
        for (t, notch) in [(110.0, -16), (4000.0, -16), (110.0, 12), (4000.0, 12)] {
            settled(t, notch, 10);
        }
    }
}
