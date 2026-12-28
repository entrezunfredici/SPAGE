//! La scène `machine` : un gaz dans un cylindre suit un cycle entre deux thermostats. Les
//! états, la chaleur, le travail et l'entropie viennent de `physics-thermal` ; le mouvement
//! est ralenti, et le piston est un dessin que rien ne pousse.

use engine_core::{DQuat, DVec3};
use physics_thermal::{Change, Cycle, GasState, IdealGas, Path};

use super::{Drawn, Mesh, Visual};

/// Le froid (K), et les réglages du chaud.
const COLD: f64 = 300.0;
const HOTTEST: [f64; 2] = [320.0, 1200.0];
const NOTCH: f64 = 20.0;
/// Durée de chaque étape à l'écran, en s.
const PACE: f64 = 2.0;

/// Socle : centre au sol et demi-côtés ; gaz : rayon et hauteur au plus grand volume (m).
const PLACE: DVec3 = DVec3::new(-0.35, -1.0, 0.0);
const BASE: DVec3 = DVec3::new(0.36, 0.36, 0.12);
const RADIUS: f64 = 0.28;
const REACH: f64 = 1.2;
const PISTON: f64 = 0.05;
/// Tableaux : centres et demi-côtés, puis demi-côtés du tracé.
const BOARDS: [DVec3; 2] = [DVec3::new(0.80, -0.9, 0.85), DVec3::new(2.10, -0.9, 0.85)];
const BOARD: DVec3 = DVec3::new(0.62, 0.02, 0.62);
const PLOT: f64 = 0.52;
/// Points par étape.
const DOTS: usize = 24;

const RED: [f32; 3] = [0.85, 0.16, 0.08];
const BLUE: [f32; 3] = [0.12, 0.35, 0.85];
const GREY: [f32; 3] = [0.45, 0.45, 0.45];
const GREEN: [f32; 3] = [0.15, 0.65, 0.25];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Model {
    Carnot,
    Otto,
    Diesel,
    Brayton,
    Stirling,
    Refrigerator,
}

impl Model {
    const ALL: [Self; 6] = [
        Self::Carnot,
        Self::Otto,
        Self::Diesel,
        Self::Brayton,
        Self::Stirling,
        Self::Refrigerator,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Carnot => "MOTEUR DE CARNOT",
            Self::Otto => "MOTEUR A ESSENCE (OTTO)",
            Self::Diesel => "MOTEUR DIESEL",
            Self::Brayton => "TURBINE A GAZ (BRAYTON)",
            Self::Stirling => "MOTEUR DE STIRLING",
            Self::Refrigerator => "REFRIGERATEUR DE CARNOT",
        }
    }

    /// Le cycle entre `COLD` et `hot` (K), avec un litre d'air à 1 bar au froid.
    fn cycle(self, hot: f64) -> Cycle {
        let air = IdealGas::air();
        let cold = GasState::at_pressure(air, 1e5, COLD, 1e-3).expect("un litre d'air");
        let heated = |volume| {
            GasState::new(air, cold.mass(), hot, volume).expect("température et volume positifs")
        };
        let rise = hot / COLD;
        // Compression à mi-chemin entre les deux températures : le plus de travail par tour.
        let squeeze = rise.powf(0.5 / (air.gamma() - 1.0));
        match self {
            Self::Carnot | Self::Refrigerator => {
                let least = 1e-3 / (2.0 * squeeze * squeeze);
                Cycle::carnot(heated(least), 2.0, COLD)
            }
            Self::Otto => Cycle::otto(cold, squeeze, hot),
            Self::Diesel => Cycle::diesel(cold, squeeze, rise.sqrt()),
            Self::Brayton => Cycle::brayton(cold, squeeze.powf(air.gamma()), hot),
            Self::Stirling => Cycle::stirling(heated(1e-3 / 3.0), 3.0, COLD, true),
        }
        .map(|cycle| {
            if self == Self::Refrigerator {
                cycle.reversed()
            } else {
                cycle
            }
        })
        .expect("le chaud est plus chaud que le froid")
    }
}

pub struct Machine {
    model: Model,
    hot: f64,
    cycle: Cycle,
    /// Avancement dans le tour, en étapes.
    progress: f64,
}

impl Machine {
    pub fn new() -> Self {
        let (model, hot) = (Model::Carnot, 900.0);
        Self {
            model,
            hot,
            cycle: model.cycle(hot),
            progress: 0.0,
        }
    }

    /// Change de machine, et la température du chaud, en crans.
    pub fn adjust(&mut self, next: i32, warmer: i32) {
        let count = Model::ALL.len() as i32;
        let rank = Model::ALL.iter().position(|&m| m == self.model);
        let rank = (rank.unwrap_or(0) as i32 + next).rem_euclid(count);
        self.model = Model::ALL[rank as usize];
        let [low, high] = HOTTEST;
        self.hot = (self.hot + f64::from(warmer) * NOTCH).clamp(low, high);
        self.cycle = self.model.cycle(self.hot);
        if next != 0 {
            self.progress = 0.0;
        }
    }

    pub fn step(&mut self, time: f64) {
        self.progress = (self.progress + time / PACE) % self.cycle.changes().len() as f64;
    }

    /// Étape en cours et état du gaz.
    fn now(&self) -> (Change, GasState) {
        let changes = self.cycle.changes();
        let change = changes[(self.progress as usize).min(changes.len() - 1)];
        let state = change.state(self.progress.fract());
        (change, state.unwrap_or(change.end()))
    }

    /// Obstacles : le socle et son cylindre, puis les deux tableaux.
    pub fn walls() -> [(DVec3, DVec3); 3] {
        let half = DVec3::new(BASE.x, BASE.y, BASE.z + 0.5 * (REACH + PISTON));
        let [left, right] = BOARDS;
        [
            (PLACE + DVec3::Z * half.z, half),
            (left, BOARD),
            (right, BOARD),
        ]
    }

    pub fn lines(&self) -> Vec<String> {
        let (change, state) = self.now();
        let balance = self.cycle.balance();
        let joules = |x: f64| format!("{:.1} J", x.abs());
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.model.name()),
            format!(
                "CHAUD: {:.0} K (FLECHES HAUT ET BAS)   FROID: {COLD:.0} K",
                self.hot
            ),
            format!("ETAPE: {}, {}", step_name(&change), self.source(&change).0),
            format!(
                "GAZ: {:.0} K   {:.2} BAR   {:.3} L",
                state.temperature(),
                state.pressure() / 1e5,
                state.volume() * 1e3
            ),
        ];
        let limits = self.cycle.thermostats();
        if let (Some(share), Ok(limits)) = (balance.engine(), &limits) {
            lines.push(format!(
                "UN TOUR: {} DU CHAUD, TRAVAIL {}, {} AU FROID",
                joules(balance.hot),
                joules(balance.work),
                joules(balance.cold)
            ));
            lines.push(format!(
                "RENDEMENT: {:.1}%   MAXIMUM POSSIBLE: {:.1}%",
                100.0 * share,
                100.0 * limits.best_engine()
            ));
        } else if let (Some(taken), Some(given)) = (balance.refrigerator(), balance.heat_pump()) {
            lines.push(format!(
                "UN TOUR: {} PRIS AU FROID, TRAVAIL RECU {}, {} AU CHAUD",
                joules(balance.cold),
                joules(balance.work),
                joules(balance.hot)
            ));
            lines.push(format!(
                "POUR 1 J DE TRAVAIL: {taken:.2} J PRIS AU FROID, {given:.2} J DONNES AU CHAUD"
            ));
        }
        lines.push(match limits.map(|limits| balance.check(&limits)) {
            Ok(Ok(created)) => format!(
                "ENERGIE CONSERVEE   ENTROPIE CREEE: {:.3} J/K PAR TOUR",
                created.max(0.0)
            ),
            _ => "MACHINE IMPOSSIBLE".into(),
        });
        lines.push("TABLEAUX: PRESSION SELON VOLUME, TEMPERATURE SELON ENTROPIE".into());
        lines
    }

    /// Avec quoi le gaz échange de la chaleur pendant une étape, et la couleur du socle.
    fn source(&self, change: &Change) -> (&'static str, [f32; 3]) {
        let heat = self.cycle.exchanged(change);
        let cooler = self.model == Model::Refrigerator;
        if heat == 0.0 && change.heat() != 0.0 {
            ("CHALEUR DU REGENERATEUR", GREEN)
        } else if heat == 0.0 {
            ("GAZ ISOLE", GREY)
        } else if (heat > 0.0) != cooler {
            (
                if cooler {
                    "CHALEUR AU CHAUD"
                } else {
                    "CHALEUR DU CHAUD"
                },
                RED,
            )
        } else {
            (
                if cooler {
                    "CHALEUR DU FROID"
                } else {
                    "CHALEUR AU FROID"
                },
                BLUE,
            )
        }
    }

    pub fn drawn(&self) -> Vec<Drawn> {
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
        let (change, state) = self.now();
        let path: Vec<GasState> = (self.cycle.changes().iter())
            .flat_map(|c| (0..DOTS).filter_map(|k| c.state(k as f64 / DOTS as f64)))
            .collect();
        let most = path.iter().map(GasState::volume).fold(0.0, f64::max);
        let color = self.source(&change).1;
        let tint = |t: f64| {
            let share = ((t - COLD) / (HOTTEST[1] - COLD)).clamp(0.0, 1.0) as f32;
            std::array::from_fn(|k| BLUE[k] + share * (RED[k] - BLUE[k]))
        };
        let height = REACH * state.volume() / most;
        let floor = PLACE + DVec3::Z * 2.0 * BASE.z;
        let wide = |half: f64| DVec3::new(RADIUS, RADIUS, half);
        let mut drawn = vec![
            body(PLACE + DVec3::Z * BASE.z, Mesh::Cube, BASE, color, 1.0),
            body(
                floor + DVec3::Z * (0.5 * height + 0.002),
                Mesh::Cylinder,
                wide(0.5 * height),
                tint(state.temperature()),
                0.6,
            ),
            body(
                floor + DVec3::Z * (height + 0.5 * PISTON + 0.004),
                Mesh::Cylinder,
                wide(0.5 * PISTON),
                [0.62, 0.64, 0.68],
                1.0,
            ),
            body(
                floor + DVec3::Z * 0.5 * (REACH + PISTON),
                Mesh::Cylinder,
                wide(0.5 * (REACH + PISTON)) * DVec3::new(1.06, 1.06, 1.0),
                [0.8, 0.9, 0.95],
                0.12,
            ),
        ];
        // Pression et volume en échelle logarithmique : le chaud les change beaucoup.
        let axes: [fn(&GasState) -> [f64; 2]; 2] = [
            |s| [s.volume().ln(), s.pressure().ln()],
            |s| [s.entropy(), s.temperature()],
        ];
        for (center, axes) in BOARDS.into_iter().zip(axes) {
            let mut span = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
            for state in &path {
                for (span, x) in span.iter_mut().zip(axes(state)) {
                    *span = [span[0].min(x), span[1].max(x)];
                }
            }
            let at = |state: &GasState| {
                let [x, z] = axes(state);
                let place =
                    |x: f64, [low, high]: [f64; 2]| PLOT * (2.0 * (x - low) / (high - low) - 1.0);
                center + DVec3::new(place(x, span[0]), -BOARD.y - 0.012, place(z, span[1]))
            };
            drawn.push(body(center, Mesh::Cube, BOARD, [0.93, 0.93, 0.90], 1.0));
            drawn.extend(path.iter().enumerate().map(|(k, state)| {
                let color = self.source(&self.cycle.changes()[k / DOTS]).1;
                body(at(state), Mesh::Sphere, DVec3::splat(0.018), color, 1.0)
            }));
            let marker = DVec3::splat(0.035);
            drawn.push(body(at(&state), Mesh::Sphere, marker, [0.08; 3], 1.0));
        }
        drawn
    }
}

fn step_name(change: &Change) -> &'static str {
    let grows = change.end().volume() > change.start().volume();
    match change.path() {
        Some(Path::Isochoric) if change.heat() > 0.0 => "CHAUFFAGE A VOLUME CONSTANT",
        Some(Path::Isochoric) => "REFROIDISSEMENT A VOLUME CONSTANT",
        Some(Path::Polytropic(0.0)) if grows => "DETENTE A PRESSION CONSTANTE",
        Some(Path::Polytropic(0.0)) => "COMPRESSION A PRESSION CONSTANTE",
        Some(Path::Polytropic(1.0)) if grows => "DETENTE A TEMPERATURE CONSTANTE",
        Some(Path::Polytropic(1.0)) => "COMPRESSION A TEMPERATURE CONSTANTE",
        _ if grows => "DETENTE ADIABATIQUE",
        _ => "COMPRESSION ADIABATIQUE",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_machine_runs_at_every_setting() {
        let mut machine = Machine::new();
        machine.adjust(0, -1000);
        for _ in 0..=45 {
            for _ in Model::ALL {
                machine.adjust(1, 0);
                for _ in 0..12 {
                    machine.step(0.25 * PACE + 0.01);
                    let lines = machine.lines();
                    assert_eq!(lines.len(), 8, "{lines:?}");
                    assert!(lines[6].starts_with("ENERGIE CONSERVEE"), "{lines:?}");
                    assert!(
                        machine.drawn().iter().all(|d| {
                            d.position.is_finite() && d.visual.scale.min_element() > 0.0
                        })
                    );
                }
            }
            machine.adjust(0, 1);
        }
        assert_eq!(machine.hot, HOTTEST[1]);
    }

    #[test]
    fn carnot_beats_the_other_engines() {
        let mut machine = Machine::new();
        assert!(machine.lines()[5].contains("RENDEMENT: 66.7%   MAXIMUM POSSIBLE: 66.7%"));
        assert!(machine.lines()[6].contains("CREEE: 0.000"));
        machine.adjust(1, 0);
        let lines = machine.lines();
        assert!(
            lines[5].contains("RENDEMENT: 42.3%   MAXIMUM POSSIBLE: 66.7%"),
            "{lines:?}"
        );
        assert!(!lines[6].contains("CREEE: 0.000"), "{lines:?}");
        machine.adjust(-2, 0);
        assert!(machine.lines()[5].contains("0.50 J PRIS AU FROID, 1.50 J DONNES AU CHAUD"));
    }
}
