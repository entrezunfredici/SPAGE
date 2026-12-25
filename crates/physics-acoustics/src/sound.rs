//! Du choc à la pression dans l'air.

use std::f64::consts::PI;

use engine_core::DVec3;

use crate::{AcousticsError, Elastic, Modes};

/// Masse volumique de l'air à 20 °C, en kg/m³.
pub const AIR_DENSITY: f64 = 1.204;
/// Célérité du son dans l'air à 20 °C, en m/s.
pub const SOUND_SPEED: f64 = 343.0;
/// Un son est coupé quand il a perdu ce facteur en amplitude (60 dB).
const SILENCE: f64 = 1e-3;

type Complex = (f64, f64);

fn times(a: Complex, b: Complex) -> Complex {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

fn over(a: Complex, b: Complex) -> Complex {
    let square = b.0 * b.0 + b.1 * b.1;
    let (re, im) = times(a, (b.0, -b.1));
    (re / square, im / square)
}

fn exponential(z: Complex) -> Complex {
    let size = z.0.exp();
    (size * z.1.cos(), size * z.1.sin())
}

/// Efficacité de rayonnement d'une sphère dont la surface vibre selon l'harmonique
/// d'ordre `order` (0 : elle respire, 1 : elle oscille, 2 : elle s'ovalise) :
/// puissance émise, rapportée à celle d'un plan de même vitesse. `x` est le rayon
/// multiplié par le nombre d'onde.
pub fn radiation_efficiency(order: u32, x: f64) -> f64 {
    if x <= 0.0 {
        return 0.0;
    }
    // 1 / (x² |hₙ'(x)|²), avec h₋₁ et h₀ sphériques de Hankel (à une phase près).
    let (sin, cos) = x.sin_cos();
    let mut before = (cos / x, sin / x);
    let mut now = (sin / x, -cos / x);
    for n in 0..order {
        let factor = f64::from(2 * n + 1) / x;
        let next = (factor * now.0 - before.0, factor * now.1 - before.1);
        (before, now) = (now, next);
    }
    let factor = f64::from(order + 1) / x;
    let slope = (before.0 - factor * now.0, before.1 - factor * now.1);
    1.0 / (x * x * (slope.0 * slope.0 + slope.1 * slope.1))
}

/// Durée d'un choc élastique entre deux boules (Hertz), en s. `mass` et `radius` :
/// masse et rayon réduits (`1/m = 1/m₁ + 1/m₂`) ; `a`, `b` : les deux matières ;
/// `speed` : vitesse d'approche, en m/s.
pub fn contact_time(mass: f64, radius: f64, a: Elastic, b: Elastic, speed: f64) -> f64 {
    let modulus = 1.0 / (1.0 / a.plane_modulus() + 1.0 / b.plane_modulus());
    2.87 * (mass * mass / (radius * modulus * modulus * speed)).powf(0.2)
}

/// Oscillation amortie : pression `Re(amount · ∫ g(t') exp(rate (t − t')) dt')`, où `g`
/// est la poussée du choc, d'intégrale 1.
#[derive(Debug, Clone, Copy)]
struct Tone {
    /// À 1 m, en Pa.
    amount: Complex,
    rate: Complex,
}

/// Son d'un événement, entendu à 1 m de son origine.
#[derive(Debug, Clone)]
pub struct Sound {
    tones: Vec<Tone>,
    /// Durée de la poussée, en s.
    duration: f64,
}

impl Modes {
    /// Son d'un choc : points touchés et impulsions reçues (N·s), dans le repère du
    /// corps, en une demi-sinusoïde de durée `duration` (s). `mass` (kg) est la masse du
    /// corps, infinie s'il est tenu : seules ses vibrations s'entendent alors.
    pub fn strike(
        &self,
        blows: &[(DVec3, DVec3)],
        duration: f64,
        mass: f64,
    ) -> Result<Sound, AcousticsError> {
        let finite = blows.iter().all(|(p, j)| p.is_finite() && j.is_finite());
        if !(finite && duration.is_finite() && duration > 0.0) {
            return Err(AcousticsError::InvalidShape("choc non fini ou sans durée"));
        }
        let mut given = vec![0.0; self.modes.len()];
        for &(point, impulse) in blows {
            for (sum, shape) in given.iter_mut().zip(self.displacements(point)) {
                *sum += shape.dot(impulse);
            }
        }
        let mut tones: Vec<Tone> = self
            .modes
            .iter()
            .zip(given)
            .map(|(mode, given)| Tone {
                amount: (mode.loudness * given, 0.0),
                rate: (-mode.decay, mode.pulsation),
            })
            .collect();
        // Le corps change brusquement de vitesse et pousse l'air. Sphère rigide :
        // p = ρ c V (a/r) cos θ e^(−s) (cos s − sin s), s = c t / a, pour un saut de
        // vitesse V ; ici en moyenne quadratique sur les directions.
        let radius = self.radius();
        let speed = blows.iter().map(|(_, j)| *j).sum::<DVec3>().length() / mass;
        let push = AIR_DENSITY * SOUND_SPEED * speed * radius / 3.0_f64.sqrt();
        let rate = SOUND_SPEED / radius;
        // cos s − sin s = Re((1 + i) e^(i s)).
        tones.push(Tone {
            amount: (push, push),
            rate: (-rate, rate),
        });
        Ok(Sound { tones, duration })
    }

    /// Son d'une force qui varie : `force` donne, `rate` fois par seconde, le facteur
    /// appliqué aux forces `pushes` (points et N, dans le repère du corps). Pression à
    /// 1 m, en Pa, au même rythme, jusqu'à `longest` secondes après la fin de la force.
    pub fn respond(
        &self,
        pushes: &[(DVec3, DVec3)],
        force: &[f64],
        rate: f64,
        mass: f64,
        longest: f64,
    ) -> Result<Vec<f32>, AcousticsError> {
        // Une impulsion par valeur ; la durée n'a pas d'effet ici.
        let sound = self.strike(pushes, 1.0 / rate, mass)?;
        let slowest = sound.length().min(longest);
        let mut out = vec![0.0; force.len() + (slowest * rate) as usize];
        for tone in &sound.tones {
            if tone.rate.1 > PI * rate || tone.amount == (0.0, 0.0) {
                continue;
            }
            let step = exponential((tone.rate.0 / rate, tone.rate.1 / rate));
            let last = force.len() + (-SILENCE.ln() / -tone.rate.0 * rate) as usize;
            let mut state = (0.0, 0.0);
            for (index, sample) in out.iter_mut().enumerate().take(last) {
                state = times(state, step);
                if let Some(push) = force.get(index) {
                    state.0 += tone.amount.0 * push / rate;
                    state.1 += tone.amount.1 * push / rate;
                }
                *sample += state.0 as f32;
            }
        }
        Ok(out)
    }

    /// Son d'une cassure : la force `force` (N) qui tenait le corps au point `point`
    /// disparaît en `duration` (s), et le corps vibre autour de son nouvel équilibre.
    pub fn snap(&self, point: DVec3, force: DVec3, duration: f64) -> Result<Sound, AcousticsError> {
        let mut sound = self.strike(&[(point, force)], duration, f64::INFINITY)?;
        // Un échelon de force donne à chaque mode la vitesse d'une impulsion force / ω,
        // un quart de période plus tard.
        for tone in &mut sound.tones {
            let (amount, pulsation) = (tone.amount.0, tone.rate.1);
            tone.amount = (0.0, -amount / pulsation);
        }
        Ok(sound)
    }
}

impl Sound {
    /// Pression la plus forte possible à 1 m, en Pa : somme des amplitudes.
    pub fn strength(&self) -> f64 {
        self.tones
            .iter()
            .map(|tone| self.after(tone))
            .map(|(re, im)| re.hypot(im))
            .sum()
    }

    /// `∫₀ᵀ g(t') exp(−rate t') dt'` pour la demi-sinusoïde `g`, d'intégrale 1.
    fn driven(&self, rate: Complex, end: f64) -> Complex {
        let pulse = PI / self.duration;
        // sin(w t) = Im : deux exponentielles de pulsations ±w.
        let part = |sign: f64| {
            let z = (-rate.0, -rate.1 + sign * pulse);
            if z.0.hypot(z.1) * self.duration < 1e-6 {
                return (end, 0.0);
            }
            let e = exponential((z.0 * end, z.1 * end));
            over((e.0 - 1.0, e.1), z)
        };
        let (plus, minus) = (part(1.0), part(-1.0));
        // (plus − minus) / 2i, fois l'amplitude π / 2T.
        let scale = pulse / 4.0;
        (scale * (plus.1 - minus.1), -scale * (plus.0 - minus.0))
    }

    /// Amplitude complexe après la poussée, ramenée à l'instant zéro.
    fn after(&self, tone: &Tone) -> Complex {
        times(tone.amount, self.driven(tone.rate, self.duration))
    }

    /// Durée après laquelle plus rien ne s'entend, en s.
    pub fn length(&self) -> f64 {
        let slowest = self
            .tones
            .iter()
            .filter(|tone| tone.amount != (0.0, 0.0))
            .map(|tone| -tone.rate.0)
            .fold(f64::INFINITY, f64::min);
        self.duration
            + if slowest.is_finite() {
                -SILENCE.ln() / slowest
            } else {
                0.0
            }
    }

    /// Ajoute à `samples`, au rythme de `rate` valeurs par seconde, la pression (Pa)
    /// reçue à 1 m. La première valeur est prise `start` secondes après le début du choc.
    pub fn add_to(&self, samples: &mut [f32], rate: f64, start: f64) {
        for tone in &self.tones {
            // Au-delà de la moitié du rythme, la note en deviendrait une autre.
            if tone.rate.1 > PI * rate || tone.amount == (0.0, 0.0) {
                continue;
            }
            let step = exponential((tone.rate.0 / rate, tone.rate.1 / rate));
            let steady = self.after(tone);
            let mut turning: Option<Complex> = None;
            let last = (-SILENCE.ln() / -tone.rate.0 + self.duration - start) * rate;
            for (index, sample) in samples.iter_mut().enumerate().take(last.max(0.0) as usize) {
                let time = start + index as f64 / rate;
                if time < 0.0 {
                    continue;
                }
                let wave = |time: f64| exponential((tone.rate.0 * time, tone.rate.1 * time));
                let value = if time < self.duration {
                    let driven = times(tone.amount, self.driven(tone.rate, time));
                    times(driven, wave(time)).0
                } else {
                    let now = turning.unwrap_or_else(|| times(steady, wave(time)));
                    turning = Some(times(now, step));
                    now.0
                };
                *sample += value as f32;
            }
        }
    }
}
