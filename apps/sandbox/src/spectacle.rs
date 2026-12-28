//! Mode spectaculaire : quand quelque chose explose ou s'écroule, le temps ralentit
//! et la caméra va tourner autour, puis revient au joueur. Une touche l'interrompt.
//!
//! C'est une mise en scène : seuls l'horloge et le point de vue changent, jamais le
//! calcul. Toutes les durées et tous les seuils sont des choix de jeu.

use engine_core::DVec3;
use physics_structures::PartId;

use crate::camera::Camera;
use crate::scene::View;

/// Vitesse du temps pendant le ralenti.
const SLOW: f64 = 0.25;
/// Un écroulement : tant de ruptures ou de chutes, ou tant de matière (kg), en si peu de temps
/// simulé (s).
const BREAKS: usize = 4;
const HEAVY: f64 = 1_000.0;
const WINDOW: f64 = 0.5;
/// Durées réelles (s) : aller de la caméra, retour, plan sans rien de nouveau, plan
/// au plus, et repos avant le suivant.
const GO: f64 = 0.8;
const BACK: f64 = 0.5;
const QUIET: f64 = 3.5;
const LONGEST: f64 = 8.0;
const REST: f64 = 6.0;
/// Repos (s) d'une scène neuve : ses pièces peuvent tomber en se posant.
const START: f64 = 1.5;
/// Distance de la caméra (m), hauteur au-dessus du sujet et rotation (rad, rad/s).
const NEAR: f64 = 4.5;
const FAR: f64 = 8.0;
const RISE: f64 = 0.35;
const TURN: f64 = 0.12;
/// Temps (s) que met le regard à suivre le sujet.
const FOLLOW: f64 = 0.25;

/// Ce qui vient d'exploser, de casser ou de se mettre à tomber.
#[derive(Debug, Clone, Copy)]
pub struct Event {
    pub point: DVec3,
    /// Masse en jeu, en kg.
    pub mass: f64,
    /// La pièce à suivre ; aucune pour une explosion.
    pub part: Option<PartId>,
}

/// Le plan en cours.
struct Shot {
    focus: DVec3,
    part: Option<PartId>,
    /// Angle de la caméra autour du sujet, et sa distance.
    around: f64,
    distance: f64,
    age: f64,
    /// Temps depuis le dernier événement.
    quiet: f64,
}

impl Shot {
    fn eye(&self) -> DVec3 {
        let flat = RISE.cos();
        let out = DVec3::new(
            flat * self.around.cos(),
            flat * self.around.sin(),
            RISE.sin(),
        );
        let eye = self.focus + self.distance * out;
        eye.with_z(eye.z.max(0.5))
    }
}

pub struct Spectacle {
    /// Événements récents et leur âge, en temps simulé.
    recent: Vec<(f64, Event)>,
    shot: Option<Shot>,
    /// Le plan est en cours ; sinon la caméra revient au joueur.
    rolling: bool,
    /// Part du chemin faite entre le joueur et le plan.
    way: f64,
    rest: f64,
}

/// L'événement à montrer : une explosion d'abord, puis le plus lourd.
fn main_event<'a>(events: impl Iterator<Item = &'a Event>) -> Option<Event> {
    let rank = |e: &Event| if e.part.is_none() { f64::MAX } else { e.mass };
    events.max_by(|a, b| rank(a).total_cmp(&rank(b))).copied()
}

fn smooth(t: f64) -> f64 {
    t * t * (3.0 - 2.0 * t)
}

impl Spectacle {
    /// Pour une scène neuve.
    pub fn new() -> Self {
        Self {
            recent: Vec::new(),
            shot: None,
            rolling: false,
            way: 0.0,
            rest: START,
        }
    }

    /// Le joueur n'a pas la main.
    pub fn is_rolling(&self) -> bool {
        self.rolling
    }

    /// Vitesse du temps, à partir de celle des paramètres.
    pub fn speed(&self, chosen: f64) -> f64 {
        // Le ralenti est immédiat, un souffle ne dure pas ; il se retire peu à peu.
        let part = if self.rolling { 1.0 } else { smooth(self.way) };
        chosen + part * (chosen.min(SLOW) - chosen)
    }

    /// Ce qui s'est passé pendant `simulated` secondes. Un plan ne commence que si
    /// `allowed` ; `eye` est la place du joueur.
    pub fn notice(
        &mut self,
        events: Vec<Event>,
        simulated: f64,
        allowed: bool,
        eye: DVec3,
        view: &View,
    ) {
        if self.rolling {
            if let Some(shot) = &mut self.shot
                && let Some(event) = main_event(events.iter())
            {
                shot.quiet = 0.0;
                // La pièce suivie s'est brisée : suivre son plus gros reste.
                let gone = |id| !view.poses().any(|(other, ..)| other == id);
                if shot.part.is_some_and(gone) {
                    shot.part = event.part;
                }
            }
            return;
        }
        for (age, _) in &mut self.recent {
            *age += simulated;
        }
        self.recent.retain(|(age, _)| *age <= WINDOW);
        self.recent.extend(events.into_iter().map(|e| (0.0, e)));
        let recent = || self.recent.iter().map(|(_, event)| event);
        let mass: f64 = recent().map(|e| e.mass).sum();
        let enough =
            recent().any(|e| e.part.is_none()) || self.recent.len() >= BREAKS || mass >= HEAVY;
        if !allowed || self.rest > 0.0 || !enough {
            return;
        }
        let Some(event) = main_event(recent()) else {
            return;
        };
        let from = eye - event.point;
        let mut shot = Shot {
            focus: event.point,
            part: event.part,
            around: from.y.atan2(from.x),
            distance: from.length().clamp(NEAR, FAR),
            age: 0.0,
            quiet: 0.0,
        };
        // Au plus près du côté du joueur, là où rien ne cache le sujet.
        let start = shot.around;
        for offset in [0.0, 0.5, -0.5, 1.0, -1.0, 1.6, -1.6, 2.4, -2.4, 3.1] {
            shot.around = start + offset;
            if view.is_clear(shot.eye(), shot.focus, shot.part) {
                break;
            }
            shot.around = start;
        }
        self.shot = Some(shot);
        self.rolling = true;
        self.recent.clear();
    }

    /// `elapsed` secondes réelles passent ; `place` dit où une pièce est affichée.
    pub fn tick(&mut self, elapsed: f64, place: impl Fn(PartId) -> Option<DVec3>) {
        self.rest = (self.rest - elapsed).max(0.0);
        let Some(shot) = &mut self.shot else {
            return;
        };
        if let Some(target) = shot.part.and_then(place) {
            shot.focus += (target - shot.focus) * (1.0 - (-elapsed / FOLLOW).exp());
        }
        shot.around += TURN * elapsed;
        shot.age += elapsed;
        shot.quiet += elapsed;
        let over = shot.quiet >= QUIET || shot.age >= LONGEST;
        if self.rolling {
            self.way = (self.way + elapsed / GO).min(1.0);
            if over {
                self.stop();
            }
        } else {
            self.way -= elapsed / BACK;
            if self.way <= 0.0 {
                self.way = 0.0;
                self.shot = None;
            }
        }
    }

    /// Rend la main au joueur.
    pub fn stop(&mut self) {
        if self.rolling {
            self.rolling = false;
            self.rest = REST;
        }
    }

    /// Le point de vue à afficher.
    pub fn camera(&self, player: &Camera) -> Camera {
        match &self.shot {
            Some(shot) => player.toward(&Camera::facing(shot.eye(), shot.focus), smooth(self.way)),
            None => *player,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Kind, Scene};

    fn ready() -> Spectacle {
        let mut show = Spectacle::new();
        show.tick(START, |_| None);
        show
    }

    const EYE: DVec3 = DVec3::new(0.0, -4.5, 1.8);

    fn event(mass: f64, part: Option<PartId>) -> Event {
        Event {
            point: DVec3::new(0.0, 0.0, 1.0),
            mass,
            part,
        }
    }

    #[test]
    fn an_explosion_slows_time_then_gives_the_view_back() {
        let view = Scene::new(Kind::Site).unwrap().view();
        let player = Camera::new();
        let mut show = ready();
        show.notice(vec![event(0.0, None)], 0.01, false, EYE, &view);
        assert!(!show.is_rolling(), "mode éteint");
        show.notice(vec![event(0.0, None)], 0.01, true, EYE, &view);
        assert!(show.is_rolling());
        assert_eq!(show.speed(1.0), SLOW);
        for _ in 0..60 {
            show.tick(1.0 / 60.0, |_| None);
        }
        // La caméra regarde l'explosion.
        let camera = show.camera(&player);
        let toward = (event(0.0, None).point - camera.eye).normalize();
        assert!(camera.forward().dot(toward) > 0.999);
        for _ in 0..(60.0 * (QUIET + BACK)) as u32 {
            show.tick(1.0 / 60.0, |_| None);
        }
        assert!(!show.is_rolling());
        assert_eq!(show.speed(1.0), 1.0);
        assert_eq!(show.camera(&player).eye, player.eye);
        // Pas deux plans de suite.
        show.notice(vec![event(0.0, None)], 0.01, true, EYE, &view);
        assert!(!show.is_rolling());
    }

    #[test]
    fn only_a_collapse_starts_a_shot_not_a_single_break() {
        let view = Scene::new(Kind::Wall).unwrap().view();
        let part = view.poses().next().map(|(id, ..)| id);
        let mut show = ready();
        for _ in 0..BREAKS + 2 {
            // Des ruptures espacées ne s'additionnent pas.
            show.notice(vec![event(10.0, part)], 2.0 * WINDOW, true, EYE, &view);
            assert!(!show.is_rolling());
        }
        let mut heavy = ready();
        heavy.notice(vec![event(HEAVY, part)], 0.01, true, EYE, &view);
        assert!(heavy.is_rolling());
        show.notice(vec![event(10.0, part); BREAKS], 0.01, true, EYE, &view);
        assert!(show.is_rolling());
        // La caméra suit la pièce.
        let there = DVec3::new(3.0, 1.0, 0.5);
        for _ in 0..180 {
            show.tick(1.0 / 60.0, |_| Some(there));
        }
        let camera = show.camera(&Camera::new());
        assert!(camera.forward().dot((there - camera.eye).normalize()) > 0.999);
        show.stop();
        assert!(!show.is_rolling());
    }

    #[test]
    fn a_time_already_slower_is_not_made_faster() {
        let view = Scene::new(Kind::Site).unwrap().view();
        let mut show = ready();
        assert_eq!(show.speed(0.5), 0.5);
        show.notice(vec![event(0.0, None)], 0.01, true, EYE, &view);
        assert_eq!(show.speed(0.5), SLOW);
        assert_eq!(show.speed(0.1), 0.1);
    }

    #[test]
    fn the_scenes_report_what_explodes_and_falls() {
        let mut blast = Scene::new(Kind::Blast).unwrap();
        for _ in 0..250 {
            blast.step().unwrap();
        }
        assert!(blast.take_events().iter().any(|e| e.part.is_none()));
        // Des blocs empilés : rien ne casse, mais tout tombe.
        let mut wall = Scene::new(Kind::Wall).unwrap();
        for _ in 0..60 {
            wall.step().unwrap();
        }
        assert!(wall.take_events().is_empty(), "le mur tient debout");
        let (eye, ahead) = (DVec3::new(0.0, -3.0, 0.8), DVec3::Y);
        for _ in 0..3 {
            wall.throw_ball(eye, ahead).unwrap();
            for _ in 0..30 {
                wall.step().unwrap();
            }
        }
        for _ in 0..60 {
            wall.step().unwrap();
        }
        let events = wall.take_events();
        assert!(events.len() >= BREAKS, "{}", events.len());
        assert!(events.iter().all(|e| e.part.is_some() && e.mass > 0.0));
    }
}
