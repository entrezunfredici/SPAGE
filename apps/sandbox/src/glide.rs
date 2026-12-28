//! Mouvement régulier à l'écran, quand la physique rend ses pas par à-coups.
//!
//! L'affichage a sa propre horloge, en temps **simulé** : elle avance à la vitesse
//! lissée du calcul et place chaque pièce entre l'état affiché et le dernier état
//! calculé. Elle ne le dépasse jamais : rien n'est deviné, l'image a seulement un
//! peu de retard (un paquet de pas et demi au plus en régime établi). La physique n'en dépend pas.

use std::collections::BTreeMap;

use engine_core::{DQuat, DVec3};
use physics_structures::PartId;

use crate::scene::View;

type Pose = (DVec3, DQuat);

/// Durée (s) sur laquelle la vitesse affichée suit celle du calcul : le ralenti
/// s'installe et se retire progressivement.
const SETTLING: f64 = 0.3;
/// Ralentissement au plus, relatif, quand l'image rattrape le calcul.
const EASE: f64 = 0.5;

/// Avance que le calcul garde sur l'image, en paquets de pas : sans elle, l'image
/// attendrait chaque paquet un peu en retard, puis sauterait.
const RESERVE: f64 = 0.5;

pub struct Glide {
    /// Où étaient affichées les pièces à l'arrivée du dernier état.
    from: BTreeMap<PartId, Pose>,
    /// Temps simulé entre `from` et le dernier état, et part déjà affichée.
    span: f64,
    shown: f64,
    /// Temps réel depuis le dernier état.
    waited: f64,
    /// Temps simulé par seconde réelle, et par paquet de pas ; lissés.
    pace: f64,
    batch: f64,
}

impl Default for Glide {
    fn default() -> Self {
        Self {
            from: BTreeMap::new(),
            span: 0.0,
            shown: 0.0,
            waited: 0.0,
            pace: 1.0,
            batch: 0.0,
        }
    }
}

impl Glide {
    /// Le temps réel passe. En pause (`running` faux), l'image finit de rejoindre
    /// le calcul, sans prendre l'attente pour une lenteur.
    pub fn tick(&mut self, elapsed: f64, running: bool) {
        if running {
            self.waited += elapsed;
        }
        // Trop loin du calcul, l'image accélère ; trop près, elle freine.
        let lag = if self.batch > 0.0 {
            (self.span / ((1.0 + RESERVE) * self.batch)).max(EASE)
        } else {
            1.0
        };
        self.shown = (self.shown + elapsed * self.pace * lag).min(self.span);
    }

    /// Le temps vient d'être ralenti à cette vitesse : l'image n'attend pas de le mesurer.
    pub fn limit(&mut self, speed: f64) {
        self.pace = self.pace.min(speed);
    }

    /// Un état plus récent de `simulated` secondes va remplacer `old`.
    pub fn arrive(&mut self, old: &View, simulated: f64) {
        self.from = old
            .poses()
            .map(|(id, position, orientation)| (id, self.place(id, position, orientation)))
            .collect();
        self.span += simulated - self.shown;
        self.shown = 0.0;
        if simulated > 0.0 && self.waited > 0.0 {
            let weight = 1.0 - (-self.waited / SETTLING).exp();
            self.pace += weight * (simulated / self.waited - self.pace);
            self.batch = if self.batch > 0.0 {
                self.batch + weight * (simulated - self.batch)
            } else {
                simulated
            };
            self.waited = 0.0;
        }
    }

    /// Où montrer une pièce dont le dernier état connu est donné. Une pièce qui
    /// vient d'apparaître est montrée à sa place.
    pub fn place(&self, id: PartId, position: DVec3, orientation: DQuat) -> Pose {
        match self.from.get(&id) {
            Some(&(from, turn)) if self.shown < self.span => {
                let part = self.shown / self.span;
                (from.lerp(position, part), turn.slerp(orientation, part))
            }
            _ => (position, orientation),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Kind, Scene, TIME_STEP};

    /// Hauteurs affichées d'une boule lancée, quand la physique rend `steps` pas
    /// toutes les `every` images de 10 ms ; et hauteurs calculées au même moment.
    fn play(steps: u32, every: usize, frames: usize) -> Vec<(f64, f64)> {
        let mut scene = Scene::new(Kind::Site).unwrap();
        scene
            .ball(DVec3::new(20.0, 20.0, 30.0), DVec3::X * 5.0)
            .unwrap();
        let mut view = scene.view();
        let id = view.poses().last().unwrap().0;
        let x = |view: &View, glide: Option<&Glide>| {
            let (_, at, turn) = view.poses().find(|pose| pose.0 == id).unwrap();
            glide.map_or(at, |glide| glide.place(id, at, turn).0).x
        };
        let mut glide = Glide::default();
        let mut shown = Vec::new();
        for frame in 1..=frames {
            glide.tick(0.01, true);
            if frame % every == 0 {
                for _ in 0..steps {
                    scene.step().unwrap();
                }
                glide.arrive(&view, f64::from(steps) * TIME_STEP);
                view = scene.view();
            }
            shown.push((x(&view, Some(&glide)), x(&view, None)));
        }
        shown
    }

    /// Un pas toutes les 8 images : sans lissage, 7 images sur 8 sont immobiles puis
    /// la pièce saute. Avec, elle avance à chaque image, sans dépasser le calcul.
    #[test]
    fn slow_steps_are_shown_as_a_steady_motion() {
        let shown = play(1, 8, 400);
        let moves: Vec<f64> = shown[200..].windows(2).map(|w| w[1].0 - w[0].0).collect();
        let mean = moves.iter().sum::<f64>() / moves.len() as f64;
        for step in &moves {
            assert!((step / mean - 1.0).abs() < 0.2, "{step} m pour {mean}");
        }
        let late = 2.5 * 5.0 * TIME_STEP;
        for (at, computed) in shown {
            assert!(at <= computed + 1e-9, "l'image devance le calcul");
            assert!(computed - at <= late, "{} m de retard", computed - at);
        }
    }

    /// 90 images/s pour 120 pas/s : un ou deux pas par image. Puis le calcul tombe à un
    /// pas toutes les 5 images (15 % de la vitesse réelle) : la vitesse affichée baisse
    /// sans à-coup vers l'avant, et l'image reste proche du calcul.
    #[test]
    fn the_motion_stays_even_at_full_speed_and_through_a_slowdown() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let from = DVec3::new(20.0, 20.0, 60.0);
        scene.ball(from, DVec3::X).unwrap();
        let mut view = scene.view();
        let id = view.poses().last().unwrap().0;
        let x = |view: &View| view.poses().find(|pose| pose.0 == id).unwrap().1.x;
        let mut glide = Glide::default();
        let (mut pending, mut last) = (0.0, 20.0);
        let (mut raw, mut smooth, mut before) = (0.0_f64, 0.0_f64, 20.0);
        let frame = 1.0 / 90.0;
        for i in 0..360 {
            glide.tick(frame, true);
            pending += frame;
            let mut steps = 0;
            if i < 180 {
                while pending >= TIME_STEP {
                    pending -= TIME_STEP;
                    steps += 1;
                }
            } else if i % 5 == 0 {
                steps = 1;
            }
            for _ in 0..steps {
                scene.step().unwrap();
            }
            if steps > 0 {
                glide.arrive(&view, f64::from(steps) * TIME_STEP);
                view = scene.view();
            }
            let at = glide.place(id, DVec3::X * x(&view), DQuat::IDENTITY).0.x;
            let computed = x(&view);
            // Écart relatif à la vitesse réelle de 1 m/s.
            if (90..180).contains(&i) {
                raw = raw.max(((computed - before) / frame - 1.0).abs());
                smooth = smooth.max(((at - last) / frame - 1.0).abs());
            }
            if i >= 180 {
                assert!((at - last) / frame < 1.6, "bond en avant à l'image {i}");
            }
            assert!(at >= last - 1e-12, "retour en arrière à l'image {i}");
            assert!(computed - at < 0.04, "{} s de retard", computed - at);
            (last, before) = (at, computed);
        }
        assert!(smooth < 0.7 * raw, "à-coups : {smooth} contre {raw}");
        println!("à-coups {smooth:.2} contre {raw:.2}");
    }

    /// En pause, l'image finit de rejoindre le dernier état calculé.
    #[test]
    fn the_picture_joins_the_last_state_when_paused() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        scene.ball(DVec3::new(20.0, 20.0, 30.0), DVec3::X).unwrap();
        let old = scene.view();
        for _ in 0..3 {
            scene.step().unwrap();
        }
        let new = scene.view();
        let mut glide = Glide::default();
        glide.tick(0.5, true);
        glide.arrive(&old, 3.0 * TIME_STEP);
        let (id, at, turn) = new.poses().last().unwrap();
        assert_ne!(glide.place(id, at, turn).0, at);
        for _ in 0..100 {
            glide.tick(0.01, false);
        }
        assert_eq!(glide.place(id, at, turn), (at, turn));
    }

    /// Une pose sans pas de calcul apparaît tout de suite à sa place.
    #[test]
    fn a_new_piece_is_shown_where_it_is() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let old = scene.view();
        scene.ball(DVec3::new(20.0, 20.0, 3.0), DVec3::X).unwrap();
        let new = scene.view();
        let mut glide = Glide::default();
        glide.arrive(&old, 0.0);
        for (id, at, turn) in new.poses() {
            assert_eq!(glide.place(id, at, turn), (at, turn));
        }
    }
}
