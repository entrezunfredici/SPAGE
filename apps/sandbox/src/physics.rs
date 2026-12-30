//! La physique sur son propre fil : un pas long ne fige ni la caméra ni
//! l'affichage.
//!
//! La scène n'a qu'un propriétaire à la fois : elle est envoyée au fil avec un
//! nombre de pas, puis revient. Rien n'est partagé ni verrouillé, et les pas
//! sont les mêmes que sans fil. Pendant son absence, l'affichage lit la dernière
//! [`View`](crate::scene::View) et les actions du joueur attendent son retour.

use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread;
use std::time::Instant;

use engine_core::SimulationError;

use crate::scene::{Scene, TIME_STEP};
use crate::sound::{Noise, Obstacle, loudest};
use crate::spectacle::Event;

/// Au-delà de ce temps, en s, la scène revient avant d'avoir fait tous les pas
/// demandés : l'affichage et les demandes du joueur n'attendent pas plus.
pub const BATCH: f64 = 0.1;

/// Ce qui s'est passé pendant des pas faits sur le fil.
pub struct Report {
    pub steps: u32,
    /// Temps de calcul, en secondes.
    pub seconds: f64,
    /// Dernière rupture.
    pub broken: Option<String>,
    /// Ce qui a explosé, cassé ou commencé à tomber.
    pub events: Vec<Event>,
    /// Bruits les plus forts.
    pub noises: Vec<Noise>,
    /// Ce qui renvoie le son, s'il y a du bruit.
    pub around: Vec<Obstacle>,
    /// Les pas se sont arrêtés sur cette erreur.
    pub error: Option<SimulationError>,
}

/// Le fil de calcul s'est arrêté : la scène qu'il avait est perdue.
#[derive(Debug)]
pub struct Lost;

pub struct Worker {
    /// La scène, quand elle n'est pas en cours de calcul.
    home: Option<Scene>,
    jobs: Sender<(Scene, u32)>,
    done: Receiver<(Scene, Report)>,
}

fn run(mut scene: Scene, steps: u32) -> (Scene, Report) {
    let start = Instant::now();
    let mut report = Report {
        steps: 0,
        seconds: 0.0,
        broken: None,
        events: Vec::new(),
        noises: Vec::new(),
        around: Vec::new(),
        error: None,
    };
    for _ in 0..steps {
        if let Err(error) = scene.step() {
            report.error = Some(error);
            break;
        }
        for mut noise in scene.take_noises() {
            noise.time = f64::from(report.steps) * TIME_STEP;
            report.noises.push(noise);
        }
        report.events.extend(scene.take_events());
        report.steps += 1;
        report.broken = scene.take_broken().or(report.broken);
        if start.elapsed().as_secs_f64() > BATCH {
            break;
        }
    }
    loudest(&mut report.noises);
    if !report.noises.is_empty() {
        report.around = scene.obstacles();
    }
    report.seconds = start.elapsed().as_secs_f64();
    (scene, report)
}

impl Worker {
    pub fn new(scene: Scene) -> std::io::Result<Self> {
        let (jobs, received) = mpsc::channel::<(Scene, u32)>();
        let (send, done) = mpsc::channel();
        // Le fil se termine quand `jobs` est abandonné.
        thread::Builder::new()
            .name("physique".into())
            .spawn(move || {
                for (scene, steps) in received {
                    if send.send(run(scene, steps)).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            home: Some(scene),
            jobs,
            done,
        })
    }

    /// Reprend la scène si le calcul est fini, sans attendre.
    pub fn collect(&mut self) -> Result<Option<Report>, Lost> {
        if self.home.is_some() {
            return Ok(None);
        }
        match self.done.try_recv() {
            Ok((scene, report)) => {
                self.home = Some(scene);
                Ok(Some(report))
            }
            Err(TryRecvError::Empty) => Ok(None),
            Err(TryRecvError::Disconnected) => Err(Lost),
        }
    }

    /// La scène, si elle n'est pas en cours de calcul.
    pub fn scene(&mut self) -> Option<&mut Scene> {
        self.home.as_mut()
    }

    /// Lance des pas. Sans effet si un calcul est déjà en cours.
    pub fn start(&mut self, steps: u32) -> Result<(), Lost> {
        if steps > 0
            && let Some(scene) = self.home.take()
        {
            self.jobs.send((scene, steps)).map_err(|_| Lost)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use engine_core::DVec3;

    use super::*;
    use crate::scene::Kind;

    fn bits(scene: &Scene) -> Vec<u64> {
        scene
            .view()
            .drawn(false)
            .flat_map(|body| {
                let (p, q) = (body.position, body.orientation);
                [p.x, p.y, p.z, q.x, q.y, q.z, q.w].map(f64::to_bits)
            })
            .collect()
    }

    #[test]
    fn the_thread_gives_the_same_bits_as_direct_steps() {
        let wall = || {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            scene
                .throw_ball(DVec3::new(0.0, -3.0, 0.8), DVec3::Y)
                .unwrap();
            scene
        };
        let mut direct = wall();
        for _ in 0..90 {
            direct.step().unwrap();
        }

        // Le fil rend la scène après `BATCH` s même s'il reste des pas (lent en
        // debug) : on compte les pas réellement faits et on redemande le reste.
        let mut worker = Worker::new(wall()).unwrap();
        let mut done = 0;
        while done < 90 {
            worker.start(3.min(90 - done)).unwrap();
            // Un second départ pendant le calcul ne fait rien.
            worker.start(3).unwrap();
            let report = loop {
                if let Some(report) = worker.collect().unwrap() {
                    break report;
                }
                thread::yield_now();
            };
            assert!(report.error.is_none(), "{:?}", report.error);
            assert!(report.steps >= 1 && report.steps <= 3, "{}", report.steps);
            done += report.steps;
        }
        assert_eq!(bits(worker.scene().unwrap()), bits(&direct));
    }
}
