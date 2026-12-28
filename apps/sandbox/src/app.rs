//! Fenêtre, entrées et boucle : la physique avance à pas fixe sur son fil,
//! l'affichage à sa propre cadence.

use std::collections::{BTreeMap, HashSet};
use std::error::Error;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use winit::application::ApplicationHandler;
use winit::event::{
    DeviceEvent, DeviceId, ElementState, MouseButton, MouseScrollDelta, WindowEvent,
};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{KeyCode, PhysicalKey};
use winit::window::{CursorGrabMode, Window, WindowId};

use engine_core::DVec3;
use physics_structures::Fixing;

use crate::build::{Brush, Mode};
use crate::camera::Camera;
use crate::glide::Glide;
use crate::hud;
use crate::live::Live;
use crate::menu::{Menu, Outcome, Page};
use crate::mesh::Vertex;
use crate::pace::Pace;
use crate::photo::{Engine, Photo};
use crate::physics::{Lost, Worker};
use crate::player::{self, LOWEST_EYE};
use crate::render::{Frame, Renderer};
use crate::replay::{Playback, Recording};
use crate::scene::{Drawn, Kind, Pending, Refusal, Scene, TIME_STEP, View, compute};
use crate::settings::{Play, Precision, Settings};
use crate::sizes::Sizes;
use crate::sketch::{Drawing, Tool};
use crate::sound::{Ear, Speaker};
use crate::spectacle::Spectacle;
use crate::storage::{self, Saved, Scenario};

/// Au-delà, la simulation ralentit au lieu de bloquer l'affichage.
const MAX_STEPS_PER_FRAME: u32 = 3;
/// Au-delà de ce temps de calcul d'un pas, en s, un seul pas est lancé à la
/// fois : l'image suit chaque pas au lieu d'un sur trois.
const SLOW_STEP: f64 = 0.05;
/// Au laboratoire, pas demandés à chaque envoi ; le fil rend la scène plus tôt
/// quand ils sont longs.
const LAB_STEPS: u32 = 60;

/// Demande du joueur qui touche à la scène : elle attend que la scène soit
/// disponible, avec le regard du moment du clic.
enum Action {
    Load(Kind),
    Remove {
        eye: DVec3,
        forward: DVec3,
    },
    /// Clic droit : préparer une pose, ou valider celle en attente.
    Place {
        brush: Brush,
        eye: DVec3,
        forward: DVec3,
    },
    /// Glisser la pose en attente, vers la droite et vers le haut, en mètres.
    Nudge {
        forward: DVec3,
        right: f64,
        up: f64,
    },
    /// Clic droit relâché : une pose sans fixation à choisir se termine.
    Release,
    Pick {
        eye: DVec3,
        forward: DVec3,
    },
    Throw {
        eye: DVec3,
        forward: DVec3,
    },
    /// Chauffer ou allumer ce qui est visé.
    Torch {
        eye: DVec3,
        forward: DVec3,
    },
    /// Faire exploser un nuage d'essence au point visé.
    Explode {
        eye: DVec3,
        forward: DVec3,
    },
    /// Percer la pièce visée d'un trou de la forme du pinceau.
    Drill {
        brush: Brush,
        eye: DVec3,
        forward: DVec3,
    },
    /// Donner un corps au joueur à cet endroit, ou le retirer.
    Body(Option<DVec3>),
    Precision(Precision),
    /// Mode éco d'Optimix, actif ou non.
    Eco(bool),
    /// Crans de température et de pression des échantillons.
    Adjust(i32, i32),
    /// Commencer à enregistrer, s'il n'y a pas déjà un enregistrement.
    Record,
    SaveScenario,
    OpenScenario(Scenario),
}

struct Graphics {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    renderer: Renderer,
    /// Une photo remplace la scène.
    photo: bool,
    /// La lumière en direct remplace l'affichage ordinaire.
    light: bool,
    /// Son calcul, créé à la première demande.
    live: Option<Live>,
    /// Taille de l'affichage ordinaire selon la puissance de la machine.
    pace: Pace,
}

impl Graphics {
    fn new(event_loop: &ActiveEventLoop) -> Result<Self, Box<dyn Error>> {
        let window = Arc::new(
            event_loop.create_window(
                Window::default_attributes()
                    .with_title("SPAGE")
                    .with_inner_size(winit::dpi::LogicalSize::new(1280, 720)),
            )?,
        );
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle(
            Box::new(event_loop.owned_display_handle()),
        ));
        let surface = instance.create_surface(window.clone())?;
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            ..Default::default()
        }))?;
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                // La lumière en direct a de grands tampons.
                required_limits: adapter.limits(),
                ..Default::default()
            }))?;
        let size = window.inner_size();
        let config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .ok_or("surface incompatible avec la carte graphique")?;
        surface.configure(&device, &config);
        let renderer = Renderer::new(&device, &queue, config.format, config.width, config.height);
        Ok(Self {
            window,
            surface,
            device,
            queue,
            config,
            renderer,
            photo: false,
            light: false,
            live: None,
            pace: Pace::ordinary(),
        })
    }

    fn resize(&mut self, width: u32, height: u32) {
        if width > 0 && height > 0 {
            self.config.width = width;
            self.config.height = height;
            self.surface.configure(&self.device, &self.config);
            self.renderer.resize(&self.device, width, height);
        }
    }

    /// Montre cette photo à la place de la scène, ou la scène.
    fn show(&mut self, photo: Option<&mut Photo>) {
        self.photo = photo.is_some();
        if let Some(photo) = photo
            && let Some(pixels) = photo.take()
        {
            self.renderer
                .set_photo(&self.device, &self.queue, &pixels, photo.size());
        }
    }

    fn draw(
        &mut self,
        bodies: &[Drawn],
        fragments: &BTreeMap<u64, Arc<[Vertex]>>,
        camera: &Camera,
        (ghost, highlight): (Option<Drawn>, Option<Drawn>),
        (lines, crosshair): (&[String], bool),
        drawing: Option<&Drawing>,
    ) -> Result<(), Box<dyn Error>> {
        use wgpu::CurrentSurfaceTexture as Current;
        let frame = match self.surface.get_current_texture() {
            Current::Success(frame) | Current::Suboptimal(frame) => frame,
            Current::Outdated | Current::Lost => {
                self.surface.configure(&self.device, &self.config);
                return Ok(());
            }
            _ => return Ok(()),
        };
        let view = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        self.renderer.sync(&self.device, &self.queue, fragments);
        let size = (self.config.width, self.config.height);
        let (width, height) = (size.0 as f32, size.1 as f32);
        let mut quads = hud::layout(lines, width, height, crosshair);
        quads.extend(drawing.into_iter().flat_map(|d| d.quads(width, height)));
        let light = self.light && !self.photo;
        let mut result = Ok(());
        let mut shown: Vec<Drawn> = Vec::new();
        if light {
            let live = self
                .live
                .get_or_insert_with(|| Live::new(&self.device, self.config.format));
            // Envoyé à part, pour en mesurer la durée.
            let mut work = self.device.create_command_encoder(&Default::default());
            result = live.compute(
                &self.device,
                &self.queue,
                &mut work,
                bodies,
                fragments,
                camera,
                size,
            );
            result = result.and_then(|()| live.send(&self.device, &self.queue, work));
        } else {
            // Rallumée plus tard, elle ne repartira pas d'une vieille image.
            self.live = None;
            shown.extend(bodies);
        }
        let ordinary = !light && !self.photo;
        let small = (ordinary && self.pace.part() < 1.0).then(|| self.pace.size(size));
        self.renderer.shrink(&self.device, small);
        shown.extend(highlight);
        let content = Frame {
            view_projection: camera.view_projection(width / height),
            eye: camera.eye,
            bodies: &shown,
            ghost,
            quads: &quads,
            photo: self.photo,
            live: self.live.as_ref(),
            size,
        };
        self.renderer
            .draw(&self.device, &self.queue, &mut encoder, &view, &content);
        let start = Instant::now();
        self.queue.submit([encoder.finish()]);
        if ordinary && self.pace.due() {
            // Attendre la carte, pas l'écran : sa synchronisation fausserait la durée.
            match self.device.poll(wgpu::PollType::wait_indefinitely()) {
                Ok(_) => self.pace.adapt(start.elapsed().as_secs_f64() * 1e3),
                Err(error) => result = result.and(Err(error.into())),
            }
        }
        self.window.pre_present_notify();
        self.queue.present(frame);
        result
    }
}

struct App {
    graphics: Option<Graphics>,
    kind: Kind,
    physics: Worker,
    /// Dernière image connue de la scène.
    view: View,
    /// Lisse le mouvement des pièces entre deux états calculés, en jeu.
    glide: Glide,
    actions: Vec<Action>,
    /// Le regard du joueur ; [`App::viewpoint`] donne celui de l'écran.
    camera: Camera,
    /// Ralenti et caméra du mode spectaculaire.
    spectacle: Spectacle,
    /// Vitesse du temps à la dernière image.
    speed: f64,
    brush: Brush,
    mode: Mode,
    /// Pose en attente du choix de la fixation.
    placing: Option<Pending>,
    /// Le clic qui a commencé la pose est encore tenu : les flèches la déplacent.
    holding: bool,
    /// Dimensions en cours de saisie.
    sizes: Option<Sizes>,
    /// Le clic droit perce au lieu de poser.
    drilling: bool,
    /// Contour en cours de dessin : la souris est libre.
    drawing: Option<Drawing>,
    /// Dernière fixation choisie, proposée d'abord.
    last_fixing: Fixing,
    /// Dernier refus ou dernière rupture.
    message: String,
    settings: Settings,
    /// Aucun si l'ordinateur n'a pas de sortie son.
    speaker: Option<Speaker>,
    /// Menu ouvert : la simulation attend et les commandes de jeu sont coupées.
    menu: Option<Menu>,
    /// Position de la souris, en pixels de la fenêtre.
    cursor: (f64, f64),
    /// Un mode a été choisi depuis le dernier passage à l'accueil.
    entered: bool,
    /// Images calculées au laboratoire depuis le chargement de la scène.
    recording: Recording,
    /// Relecture en cours.
    playback: Option<Playback>,
    /// Relecture ouverte d'un fichier ; sinon on relit le calcul en cours.
    opened: Option<Recording>,
    /// Photo affichée : la simulation attend, la caméra ne bouge pas.
    photo: Option<Photo>,
    /// Photo demandée, à commencer avec les corps de la prochaine image.
    shoot: bool,
    /// Le joueur a un corps qui pousse ; sinon la caméra traverse tout.
    solid: bool,
    keys: HashSet<KeyCode>,
    captured: bool,
    paused: bool,
    last: Instant,
    /// Temps réel pas encore simulé.
    pending: f64,
    /// Les derniers pas ont dépassé [`SLOW_STEP`] chacun.
    slow: bool,
    frames: u64,
    /// Arrêt automatique, pour les essais.
    frame_limit: Option<u64>,
    report: Instant,
    report_frames: u32,
    step_time: f64,
    steps: u32,
    failure: Option<String>,
}

impl App {
    /// Exécute une demande du joueur, la scène étant disponible.
    fn apply(&mut self, action: Action) {
        let Some(scene) = self.physics.scene() else {
            return;
        };
        match action {
            Action::Load(kind) => match Scene::new(kind) {
                Ok(new) => {
                    *scene = new;
                    // Ses pièces peuvent porter les mêmes identifiants.
                    self.glide = Glide::default();
                    self.view = scene.view();
                    self.spectacle = Spectacle::new();
                    scene.set_precision(self.settings.precision);
                    scene.set_eco(self.settings.eco_active());
                    self.camera = Camera::new();
                    if self.solid
                        && let Err(error) = scene.set_player(Some(self.camera.eye))
                    {
                        eprintln!("joueur impossible : {error}");
                    }
                    self.placing = None;
                    self.message.clear();
                    self.kind = kind;
                    self.recording = Recording::default();
                    // Un replay ouvert d'un fichier, demandé en même temps que
                    // la scène, reste à l'écran.
                    if self.opened.is_none() {
                        self.playback = None;
                    }
                    // Au laboratoire, une scène neuve attend d'être lancée.
                    self.paused = self.settings.play == Play::Lab;
                }
                Err(error) => eprintln!("scène impossible : {error}"),
            },
            Action::Remove { eye, forward } => {
                if let Err(error) = scene.remove(eye, forward) {
                    eprintln!("retrait refusé : {error}");
                }
            }
            Action::Place {
                brush,
                eye,
                forward,
            } => {
                let pending = match self.placing.take() {
                    Some(pending) => pending,
                    None => match scene.prepare(&brush, eye, forward) {
                        Ok(Ok(mut pending)) => {
                            pending.prefer(self.last_fixing);
                            // Attend au moins que le clic soit relâché.
                            self.placing = Some(pending);
                            return;
                        }
                        Ok(Err(refusal)) => {
                            self.message = refusal.message().into();
                            return;
                        }
                        Err(error) => {
                            eprintln!("pose refusée : {error}");
                            return;
                        }
                    },
                };
                self.last_fixing = pending.fixing();
                if let Err(error) = scene.confirm(pending) {
                    eprintln!("pose refusée : {error}");
                }
            }
            Action::Nudge { forward, right, up } => {
                if let Some(pending) = self.placing.take() {
                    let (pending, moved) = scene.nudge(pending, forward, right, up);
                    self.placing = Some(pending);
                    self.message = if moved {
                        String::new()
                    } else {
                        Refusal::Occupied.message().into()
                    };
                }
            }
            Action::Release => {
                if let Some(pending) = self.placing.take_if(|pending| !pending.has_choice())
                    && let Err(error) = scene.confirm(pending)
                {
                    eprintln!("pose refusée : {error}");
                }
            }
            Action::Drill {
                brush,
                eye,
                forward,
            } => match scene.drill(&brush, eye, forward) {
                Ok(Ok(())) => {}
                Ok(Err(refusal)) => self.message = refusal.message().into(),
                Err(error) => eprintln!("trou refusé : {error}"),
            },
            Action::Pick { eye, forward } => {
                if let Some(brush) = scene.pick(eye, forward) {
                    // La grille reste comme le joueur l'a mise.
                    let snap = self.brush.snap;
                    self.brush = Brush { snap, ..brush };
                }
            }
            Action::Body(eye) => {
                if let Err(error) = scene.set_player(eye) {
                    eprintln!("joueur impossible : {error}");
                }
            }
            Action::Throw { eye, forward } => {
                if let Err(error) = scene.throw_ball(eye, forward) {
                    eprintln!("action refusée : {error}");
                }
            }
            Action::Torch { eye, forward } => self.message = scene.torch(eye, forward).into(),
            Action::Explode { eye, forward } => match scene.explode(eye, forward) {
                Ok(true) => {}
                Ok(false) => self.message = Refusal::NoTarget.message().into(),
                Err(error) => eprintln!("explosion refusée : {error}"),
            },
            Action::Precision(precision) => scene.set_precision(precision),
            Action::Eco(eco) => scene.set_eco(eco),
            Action::Adjust(warmer, tighter) => scene.adjust(warmer, tighter),
            Action::Record => scene.record(),
            Action::SaveScenario => {
                let scenario = scene.scenario(self.settings.precision);
                let note = match storage::save_scenario(Path::new(storage::FOLDER), &scenario) {
                    Ok(file) => format!("ENREGISTRE: {}", file.to_uppercase()),
                    Err(error) => {
                        eprintln!("scénario non enregistré : {error}");
                        "ECHEC DE L ENREGISTREMENT".into()
                    }
                };
                self.say(note);
            }
            Action::OpenScenario(scenario) => match Scene::from_scenario(&scenario) {
                Ok(new) => {
                    *scene = new;
                    // Ses pièces peuvent porter les mêmes identifiants.
                    self.glide = Glide::default();
                    self.view = scene.view();
                    self.camera = Camera::new();
                    self.spectacle = Spectacle::new();
                    self.kind = scenario.kind;
                    self.placing = None;
                    self.recording = Recording::default();
                    self.playback = None;
                    self.opened = None;
                    self.message = "SCENARIO OUVERT : P POUR LANCER".into();
                }
                Err(error) => eprintln!("scénario impossible : {error}"),
            },
        }
    }

    /// Réponse à une demande : dans le menu s'il est ouvert.
    fn say(&mut self, note: String) {
        match &mut self.menu {
            Some(menu) => menu.note = note,
            None => self.message = note,
        }
    }

    /// Ouvre un fichier de sauvegarde, au laboratoire.
    fn open_file(&mut self, file: &str) {
        let folder = Path::new(storage::FOLDER);
        let result = match Saved::of(file) {
            Some(Saved::Scenario) => storage::load_scenario(folder, file).map(|scenario| {
                self.enter(Play::Lab);
                self.settings.precision = scenario.precision;
                self.actions.push(Action::OpenScenario(scenario));
            }),
            Some(Saved::Replay) => storage::load_replay(folder, file)
                .map(|recording| {
                    if self.settings.play != Play::Lab {
                        self.start(Play::Lab);
                    }
                    self.entered = true;
                    self.menu = None;
                    self.paused = true;
                    self.opened = Some(recording);
                    self.playback = Some(Playback::default());
                })
                .map_err(|error| error.to_string()),
            None => Err("genre de fichier inconnu".into()),
        };
        if let Err(error) = result {
            eprintln!("{file} : {error}");
            self.say("FICHIER ILLISIBLE".into());
        }
    }

    fn capture(&mut self, captured: bool) {
        let Some(graphics) = &self.graphics else {
            return;
        };
        let window = &graphics.window;
        let grabbed = captured
            && (window.set_cursor_grab(CursorGrabMode::Locked).is_ok()
                || window.set_cursor_grab(CursorGrabMode::Confined).is_ok());
        if !grabbed {
            // Libérer ne peut pas échouer utilement.
            let _ = window.set_cursor_grab(CursorGrabMode::None);
        }
        window.set_cursor_visible(!grabbed);
        self.captured = grabbed;
    }

    fn open(&mut self, page: Page) {
        self.capture(false);
        self.keys.clear();
        self.placing = None;
        self.menu = Some(self.page(page));
    }

    fn page(&self, page: Page) -> Menu {
        Menu::new(page)
            .with_scene(self.kind)
            .with_playing(self.entered)
    }

    /// Ce que l'écran montre : le regard du joueur, ou le plan en cours.
    fn viewpoint(&self) -> Camera {
        self.spectacle.camera(&self.camera)
    }

    /// Entre dans un mode avec une scène neuve. Le laboratoire démarre en
    /// pause, caméra libre, pour construire avant de lancer le calcul.
    fn start(&mut self, play: Play) {
        self.enter(play);
        self.actions.push(Action::Load(self.kind));
        if play == Play::Lab {
            self.message = "EN PAUSE : CONSTRUIRE PUIS P POUR LANCER".into();
        }
    }

    /// Passe dans ce mode, sans choisir la scène.
    fn enter(&mut self, play: Play) {
        self.entered = true;
        self.menu = None;
        self.playback = None;
        self.opened = None;
        self.spectacle = Spectacle::new();
        self.settings.play = play;
        self.settings.precision = play.precision();
        self.paused = play == Play::Lab;
        self.solid = play == Play::Game;
        self.pending = 0.0;
        self.actions.clear();
    }

    fn obey(&mut self, event_loop: &ActiveEventLoop, outcome: Outcome) {
        match outcome {
            Outcome::Stay => {}
            Outcome::Start(play) => self.start(play),
            Outcome::Scene(kind) => {
                self.kind = kind;
                // À l'accueil, la scène attend le choix du mode.
                if self.entered {
                    self.actions.push(Action::Load(kind));
                }
            }
            Outcome::Precision => {
                self.actions
                    .push(Action::Precision(self.settings.precision));
            }
            Outcome::Eco => self.actions.push(Action::Eco(self.settings.eco_active())),
            Outcome::Resume if !self.entered => self.open(Page::Home),
            Outcome::Resume => self.menu = None,
            Outcome::SaveScenario if self.settings.play == Play::Lab => {
                self.actions.push(Action::SaveScenario);
            }
            Outcome::SaveScenario => self.say("AU LABORATOIRE SEULEMENT".into()),
            Outcome::SaveReplay if self.recording.is_empty() => {
                self.say("AUCUN CALCUL A SAUVEGARDER".into());
            }
            Outcome::SaveReplay => {
                let folder = Path::new(storage::FOLDER);
                let note = match storage::save_replay(folder, &self.recording) {
                    Ok(file) => format!("ENREGISTRE: {}", file.to_uppercase()),
                    Err(error) => {
                        eprintln!("replay non enregistré : {error}");
                        "ECHEC DE L ENREGISTREMENT".into()
                    }
                };
                self.say(note);
            }
            Outcome::Browse => {
                let files = storage::list(Path::new(storage::FOLDER));
                self.menu = Some(Menu::files(files));
            }
            // Revenir à la page d'où l'on vient : sans scène lancée, l'accueil.
            Outcome::Back => {
                let page = if self.entered {
                    Page::Settings
                } else {
                    Page::Home
                };
                self.menu = Some(self.page(page));
            }
            Outcome::Settings => self.open(Page::Settings),
            Outcome::Open(file) => self.open_file(&file),
            Outcome::Home => {
                self.entered = false;
                self.open(Page::Home);
            }
            Outcome::Quit => event_loop.exit(),
        }
    }

    fn menu_key(&mut self, event_loop: &ActiveEventLoop, key: KeyCode) {
        let Some(mut menu) = self.menu.take() else {
            return;
        };
        let outcome = match key {
            KeyCode::ArrowUp => {
                menu.move_by(-1);
                Outcome::Stay
            }
            KeyCode::ArrowDown => {
                menu.move_by(1);
                Outcome::Stay
            }
            KeyCode::ArrowLeft => menu.adjust(-1, &mut self.settings),
            KeyCode::ArrowRight => menu.adjust(1, &mut self.settings),
            KeyCode::Enter | KeyCode::NumpadEnter => menu.activate(&mut self.settings),
            KeyCode::Escape | KeyCode::KeyO if menu.page == Page::Settings => Outcome::Resume,
            KeyCode::Escape if menu.page == Page::Files => Outcome::Back,
            KeyCode::Escape => Outcome::Quit,
            _ => Outcome::Stay,
        };
        self.menu = Some(menu);
        self.obey(event_loop, outcome);
    }

    fn pressed(&self, key: KeyCode) -> f64 {
        if self.keys.contains(&key) { 1.0 } else { 0.0 }
    }

    /// Si le fil a rendu la scène : exécuter les demandes en attente, rafraîchir
    /// la vue, puis relancer des pas.
    fn advance(&mut self) -> Result<(), Lost> {
        if let Some(speaker) = &self.speaker {
            speaker.set_level(self.settings.sound);
        }
        let mut changed = false;
        let mut simulated = 0.0;
        let mut events = Vec::new();
        if let Some(report) = self.physics.collect()? {
            let mut report = report;
            changed = true;
            self.slow = report.seconds > SLOW_STEP * f64::from(report.steps);
            self.step_time += report.seconds;
            self.steps += report.steps;
            simulated = f64::from(report.steps) * TIME_STEP;
            if let Some(broken) = report.broken {
                self.message = broken;
            }
            events = report.events;
            if self.settings.play == Play::Game
                && let Some(speaker) = &self.speaker
            {
                // Au ralenti, les chocs d'un même envoi s'espacent aussi.
                for noise in &mut report.noises {
                    noise.time /= self.speed;
                }
                speaker.play(report.noises, report.around, Ear::new(&self.viewpoint()));
            }
            if let Some(error) = report.error {
                eprintln!("simulation arrêtée : {error}. Scène rechargée.");
                self.actions.push(Action::Load(self.kind));
            }
        }
        if self.physics.scene().is_none() {
            return Ok(());
        }
        // Avant les demandes : une scène neuve efface l'enregistrement.
        if let Some(scene) = self.physics.scene() {
            self.recording.append(scene.take_chunk());
        }
        for action in std::mem::take(&mut self.actions) {
            changed = true;
            self.apply(action);
        }
        if let Some(scene) = self.physics.scene() {
            self.recording.append(scene.take_chunk());
        }
        if changed && let Some(scene) = self.physics.scene() {
            self.glide.arrive(&self.view, simulated);
            self.view = scene.view();
            if self.solid
                && let Some((body, touching)) = self.view.player()
            {
                self.camera.eye = player::caught(body, touching, self.camera.eye);
            }
            // Ne pas prendre la main au joueur qui dessine, écrit ou pose.
            let allowed = self.settings.spectacle
                && self.settings.play == Play::Game
                && self.drawing.is_none()
                && self.sizes.is_none()
                && self.placing.is_none();
            let eye = self.camera.eye;
            self.spectacle
                .notice(events, simulated, allowed, eye, &self.view);
        }
        let pouring = self.keys.contains(&KeyCode::KeyJ)
            && self.captured
            && self.drawing.is_none()
            && self.sizes.is_none();
        let hose = pouring.then(|| (self.camera.eye, self.camera.forward()));
        if self.playback.is_none()
            && let Some(scene) = self.physics.scene()
        {
            scene.steer(self.camera.eye);
            scene.hose(hose);
        }

        // Le laboratoire calcule aussi vite qu'il peut, sans suivre l'horloge.
        if self.settings.play == Play::Lab {
            let steps = if self.paused || self.menu.is_some() || self.photo.is_some() {
                0
            } else {
                LAB_STEPS
            };
            self.pending = 0.0;
            return self.physics.start(steps);
        }
        let most = if self.slow { 1 } else { MAX_STEPS_PER_FRAME };
        let mut steps = 0;
        while self.pending >= TIME_STEP && steps < most {
            self.pending -= TIME_STEP;
            steps += 1;
        }
        if steps == most {
            self.pending = 0.0;
        }
        self.physics.start(steps)
    }

    fn update(&mut self) {
        let now = Instant::now();
        let elapsed = (now - self.last).as_secs_f64().min(0.1);
        self.last = now;

        if self.menu.is_some() || self.photo.is_some() {
            // Les demandes en attente (scène neuve, précision) s'exécutent ; le
            // temps ne s'écoule pas.
            self.pending = 0.0;
            if let Err(Lost) = self.advance() {
                self.failure = Some("le fil de calcul physique s'est arrêté".into());
            }
            return;
        }
        let speed = if self.settings.play == Play::Game {
            let (view, glide) = (&self.view, &self.glide);
            self.spectacle.tick(elapsed, |part| {
                let (id, position, turn) = view.poses().find(|(id, ..)| *id == part)?;
                Some(glide.place(id, position, turn).0)
            });
            self.spectacle.speed(self.settings.speed.factor())
        } else {
            1.0
        };
        if speed < self.speed {
            self.glide.limit(speed);
        }
        self.speed = speed;
        // Positions physiques des touches : ZQSD sur un clavier français.
        let running = self.keys.contains(&KeyCode::ControlLeft);
        // Le corps vit dans le temps simulé, pas la caméra libre. Pendant un plan, le
        // joueur ne voit pas où il va : il ne bouge pas.
        let time = match (self.spectacle.is_rolling(), self.solid) {
            (true, _) => 0.0,
            (false, true) => elapsed * self.speed,
            (false, false) => elapsed,
        };
        let speed = if running { 6.0 } else { 3.0 } * time;
        let from = self.camera.eye;
        self.camera.walk(
            (self.pressed(KeyCode::KeyW) - self.pressed(KeyCode::KeyS)) * speed,
            (self.pressed(KeyCode::KeyD) - self.pressed(KeyCode::KeyA)) * speed,
            (self.pressed(KeyCode::Space) - self.pressed(KeyCode::ShiftLeft)) * speed,
        );
        let length = self.shown().seconds();
        if let Some(playback) = &mut self.playback {
            let scrub = f64::from(u8::from(self.keys.contains(&KeyCode::ArrowRight)))
                - f64::from(u8::from(self.keys.contains(&KeyCode::ArrowLeft)));
            playback.advance(elapsed, scrub, length);
        }
        if self.solid && self.playback.is_none() {
            if let Some((body, touching)) = self.view.player() {
                self.camera.eye = player::walk_limit(body, touching, from, self.camera.eye);
            }
            self.camera.eye.z = self.camera.eye.z.max(LOWEST_EYE);
        }

        if !self.paused {
            self.pending += elapsed * self.speed;
        }
        self.glide.tick(elapsed, !self.paused);
        if let Err(Lost) = self.advance() {
            self.failure = Some("le fil de calcul physique s'est arrêté".into());
        }

        self.report_frames += 1;
        let since = (now - self.report).as_secs_f64();
        if since >= 0.5 {
            let step = 1e3 * self.step_time / f64::from(self.steps.max(1));
            // Part du temps réel effectivement simulée.
            let pace = f64::from(self.steps) * TIME_STEP / since;
            if let Some(graphics) = &self.graphics {
                let state = if self.paused {
                    "en pause".to_string()
                } else {
                    format!("vitesse {:.0} %", 100.0 * pace.min(1.0))
                };
                graphics.window.set_title(&format!(
                    "SPAGE — {} — précision {}/{} — {} — {} corps dont {} endormis — {:.0} images/s — physique {step:.1} ms/pas, {state}",
                    self.settings.play.name().to_lowercase(),
                    self.settings.precision.level(),
                    Precision::LEVELS,
                    self.kind.name(),
                    self.view.len(),
                    self.view.asleep(),
                    f64::from(self.report_frames) / since,
                ));
            }
            self.report = now;
            self.report_frames = 0;
            self.step_time = 0.0;
            self.steps = 0;
        }
    }

    fn key(&mut self, event_loop: &ActiveEventLoop, key: KeyCode) {
        if self.menu.is_some() {
            self.menu_key(event_loop, key);
            return;
        }
        if self.photo.is_some() {
            self.photo_key(key);
            return;
        }
        if self.spectacle.is_rolling() {
            self.spectacle.stop();
            return;
        }
        if self.playback.is_some() {
            self.replay_key(key);
            return;
        }
        if self.sizes.is_some() {
            self.sizes_key(key);
            return;
        }
        if self.drawing.is_some() {
            self.drawing_key(key);
            return;
        }
        if self.holding && self.is_placing() {
            let (right, up) = match key {
                KeyCode::ArrowRight => (1.0, 0.0),
                KeyCode::ArrowLeft => (-1.0, 0.0),
                KeyCode::ArrowUp => (0.0, 1.0),
                KeyCode::ArrowDown => (0.0, -1.0),
                _ => (0.0, 0.0),
            };
            if (right, up) != (0.0, 0.0) {
                let fine = self.keys.contains(&KeyCode::ControlLeft);
                let step = if fine { 1e-3 } else { 1e-2 };
                self.actions.push(Action::Nudge {
                    forward: self.camera.forward(),
                    right: right * step,
                    up: up * step,
                });
                return;
            }
        }
        match key {
            KeyCode::Escape if self.placing.is_some() => self.placing = None,
            KeyCode::Tab => {
                if let Some(pending) = &mut self.placing {
                    pending.next_contact();
                }
            }
            KeyCode::Escape if self.captured => self.capture(false),
            KeyCode::Escape | KeyCode::KeyO => self.open(Page::Settings),
            KeyCode::KeyP => self.pause_or_run(),
            KeyCode::KeyR if self.settings.play == Play::Lab => {
                self.opened = None;
                if self.recording.is_empty() {
                    self.message = "RIEN A REVOIR : P LANCE LE CALCUL".into();
                } else {
                    self.placing = None;
                    self.playback = Some(Playback::default());
                }
            }
            KeyCode::KeyR => self.message = "LE REPLAY EST AU LABORATOIRE".into(),
            KeyCode::Backspace => self.actions.push(Action::Load(self.kind)),
            KeyCode::Digit1 => self.actions.push(Action::Load(Kind::Wall)),
            KeyCode::Digit2 => self.actions.push(Action::Load(Kind::Tower)),
            KeyCode::Digit3 => self.actions.push(Action::Load(Kind::Shapes)),
            KeyCode::Digit4 => self.actions.push(Action::Load(Kind::Site)),
            KeyCode::Digit5 => self.actions.push(Action::Load(Kind::Soft)),
            KeyCode::Digit6 => self.actions.push(Action::Load(Kind::Water)),
            KeyCode::Digit7 => self.actions.push(Action::Load(Kind::Lava)),
            KeyCode::Digit8 => self.actions.push(Action::Load(Kind::Air)),
            KeyCode::Digit9 => self.actions.push(Action::Load(Kind::States)),
            KeyCode::Digit0 => self.actions.push(Action::Load(Kind::Melting)),
            KeyCode::Minus => self.actions.push(Action::Load(Kind::Boiling)),
            KeyCode::Equal => self.actions.push(Action::Load(Kind::Fire)),
            KeyCode::BracketLeft => self.actions.push(Action::Load(Kind::Oil)),
            KeyCode::BracketRight => self.actions.push(Action::Load(Kind::Blast)),
            KeyCode::ArrowRight => self.actions.push(Action::Adjust(1, 0)),
            KeyCode::ArrowLeft => self.actions.push(Action::Adjust(-1, 0)),
            KeyCode::ArrowUp => self.actions.push(Action::Adjust(0, 1)),
            KeyCode::ArrowDown => self.actions.push(Action::Adjust(0, -1)),
            // Touches à la même place en AZERTY et en QWERTY.
            KeyCode::KeyG => {
                self.brush.snap = !self.brush.snap;
                let state = if self.brush.snap { "OUI" } else { "NON" };
                self.message = format!("GRILLE: {state}");
            }
            KeyCode::KeyE => {
                self.settings.magnet = !self.settings.magnet;
                let state = if self.settings.magnet { "OUI" } else { "NON" };
                self.message = format!("ATTRACTION: {state}");
            }
            // La pose en cours garde sa forme et ses dimensions.
            KeyCode::KeyC if !self.is_placing() => {
                self.message.clear();
                self.drawing = Some(Drawing::new(&self.brush));
                self.capture(false);
            }
            KeyCode::KeyB if !self.is_placing() => {
                self.drilling = !self.drilling;
                self.message.clear();
            }
            KeyCode::KeyT if self.brush.is_fixed() => {
                self.message = "TAILLE FIXE : C POUR LA CHANGER DANS LE DESSIN".into();
            }
            KeyCode::KeyT if !self.is_placing() => {
                self.message.clear();
                self.sizes = Some(Sizes::new(&self.brush));
            }
            KeyCode::KeyI => self.shoot = true,
            KeyCode::KeyL => self.settings.live = !self.settings.live,
            KeyCode::KeyH => self.settings.help = !self.settings.help,
            KeyCode::KeyX => self.settings.stress = !self.settings.stress,
            KeyCode::KeyV => {
                self.solid = !self.solid;
                let eye = self.solid.then_some(self.camera.eye);
                self.actions.push(Action::Body(eye));
                self.message = if self.solid {
                    "CORPS PHYSIQUE".into()
                } else {
                    "CAMERA LIBRE".into()
                };
            }
            KeyCode::KeyF => {
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Throw { eye, forward });
            }
            KeyCode::KeyK => {
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Torch { eye, forward });
            }
            KeyCode::KeyN => {
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Explode { eye, forward });
            }
            _ => {}
        }
    }

    fn photo_key(&mut self, key: KeyCode) {
        match key {
            KeyCode::KeyI | KeyCode::Escape => self.photo = None,
            KeyCode::Enter | KeyCode::NumpadEnter => {
                if let Some(photo) = &mut self.photo {
                    let (pixels, _) = photo.image();
                    let folder = Path::new(storage::FOLDER);
                    photo.note = match storage::save_photo(folder, &pixels, photo.size()) {
                        Ok(file) => format!("ENREGISTRE: {}", file.to_uppercase()),
                        Err(error) => {
                            eprintln!("photo non enregistrée : {error}");
                            "ECHEC DE L ENREGISTREMENT".into()
                        }
                    };
                }
            }
            _ => {}
        }
    }

    /// Le pinceau, avec l'attraction voulue par le joueur.
    fn placed_brush(&self) -> Brush {
        Brush {
            magnet: self.settings.magnet,
            ..self.brush
        }
    }

    /// Une pose attend son choix de fixation, ou d'être préparée.
    fn is_placing(&self) -> bool {
        let mut actions = self.actions.iter();
        self.placing.is_some() || actions.any(|a| matches!(a, Action::Place { .. }))
    }

    fn drawing_key(&mut self, key: KeyCode) {
        match (key, &mut self.drawing) {
            (KeyCode::Enter | KeyCode::NumpadEnter, Some(drawing)) if drawing.is_typing() => {
                drawing.close_entry();
            }
            (KeyCode::Enter | KeyCode::NumpadEnter, _) => self.finish_drawing(),
            (KeyCode::Escape, Some(drawing)) if drawing.is_typing() => drawing.cancel_entry(),
            (KeyCode::Backspace, Some(drawing)) => drawing.erase(),
            (KeyCode::Tab, Some(drawing)) => drawing.tab(),
            (KeyCode::KeyT, Some(drawing)) => drawing.sizes(),
            (_, Some(drawing)) if drawing.is_typing() => {
                if let Some(c) = typed(key) {
                    drawing.write(c);
                }
            }
            (KeyCode::KeyN, Some(drawing)) => drawing.command('N'),
            (KeyCode::KeyU, Some(drawing)) => drawing.command('U'),
            (KeyCode::KeyG, Some(drawing)) => drawing.command('G'),
            (KeyCode::KeyF, Some(drawing)) => drawing.command('F'),
            (KeyCode::Escape, _) => {
                self.drawing = None;
                self.capture(true);
            }
            (_, Some(drawing)) => {
                let digit = typed(key).and_then(|c| c.to_digit(10));
                let rank = digit.and_then(|d| (d as usize).checked_sub(1));
                if let Some(&tool) = rank.and_then(|rank| Tool::ALL.get(rank)) {
                    drawing.choose(tool);
                }
            }
            _ => {}
        }
    }

    /// Donne le contour au pinceau et reprend le jeu, s'il est valable.
    fn finish_drawing(&mut self) {
        if let Some(drawing) = &mut self.drawing
            && drawing.finish(&mut self.brush)
        {
            self.drawing = None;
            self.capture(true);
        }
    }

    /// Saisie des dimensions. Les touches de déplacement gardent leur effet.
    fn sizes_key(&mut self, key: KeyCode) {
        let Some(sizes) = &mut self.sizes else {
            return;
        };
        match key {
            KeyCode::Tab => sizes.next(),
            KeyCode::Backspace => sizes.erase(&mut self.brush),
            KeyCode::Enter | KeyCode::NumpadEnter => {
                self.close_sizes();
            }
            KeyCode::Escape => {
                self.brush = sizes.before();
                self.sizes = None;
                self.message.clear();
            }
            _ => {
                if let Some(c) = typed(key) {
                    sizes.write(c, &mut self.brush);
                }
            }
        }
    }

    /// Termine la saisie des dimensions ; `false` si un champ est à corriger.
    fn close_sizes(&mut self) -> bool {
        if self.sizes.as_mut().is_some_and(|sizes| !sizes.check()) {
            self.message = "DIMENSION A CORRIGER".into();
            return false;
        }
        if self.sizes.take().is_some() {
            self.message.clear();
        }
        true
    }

    /// Met en pause ou reprend le calcul ; au laboratoire, le lancer commence
    /// l'enregistrement.
    fn pause_or_run(&mut self) {
        self.paused = !self.paused;
        if self.settings.play == Play::Lab {
            if !self.paused {
                self.actions.push(Action::Record);
            }
            self.message = if self.paused {
                "CALCUL EN PAUSE : P POUR REPRENDRE, R POUR REVOIR".into()
            } else {
                "CALCUL EN COURS : R POUR REVOIR, P POUR ARRETER".into()
            };
        }
    }

    /// La relecture affichée.
    fn shown(&self) -> &Recording {
        self.opened.as_ref().unwrap_or(&self.recording)
    }

    fn replay_key(&mut self, key: KeyCode) {
        if key == KeyCode::KeyC {
            // Un replay ouvert n'a pas de calcul à poursuivre.
            if self.opened.is_none() {
                self.pause_or_run();
            }
            return;
        }
        let length = self.shown().seconds();
        let Some(playback) = &mut self.playback else {
            return;
        };
        match key {
            KeyCode::KeyR | KeyCode::Escape => {
                self.playback = None;
                self.opened = None;
            }
            KeyCode::KeyP => {
                // Au bout, relire depuis le début.
                if !playback.playing && playback.time >= length {
                    playback.time = 0.0;
                }
                playback.playing = !playback.playing;
            }
            KeyCode::ArrowUp => playback.faster(1),
            KeyCode::ArrowDown => playback.faster(-1),
            // Touches « , ; » et « . : » d'un clavier français.
            KeyCode::KeyM => playback.nudge(-1, length),
            KeyCode::Comma => playback.nudge(1, length),
            KeyCode::Digit0 | KeyCode::Home => playback.time = 0.0,
            KeyCode::KeyO => self.open(Page::Settings),
            KeyCode::KeyI => self.shoot = true,
            KeyCode::KeyL => self.settings.live = !self.settings.live,
            _ => {}
        }
    }

    /// Molette : choisit la fixation, le mode (Tab maintenu) ou le réglage.
    fn wheel(&mut self, notches: i32) {
        if self.photo.is_some() {
            return;
        }
        if let Some(menu) = &mut self.menu {
            menu.move_by(-notches);
        } else if let Some(playback) = &mut self.playback {
            playback.faster(notches);
        } else if let Some(pending) = &mut self.placing {
            // Vers le bas : élément suivant de la liste.
            pending.turn(-notches);
        } else if let Some(sizes) = &mut self.sizes {
            sizes.turn(notches, &mut self.brush);
        } else if let Some(drawing) = &mut self.drawing {
            // Vers le bas : face suivante.
            drawing.turn(-notches);
        } else if self.keys.contains(&KeyCode::Tab) {
            self.mode = self.mode.step(-notches);
        } else {
            self.brush.adjust(self.mode, notches);
        }
    }

    fn click(&mut self, event_loop: &ActiveEventLoop, button: MouseButton) {
        if self.photo.is_some() {
            return;
        }
        if let Some(menu) = &mut self.menu {
            if menu.point(hud::line_at(self.cursor.1 as f32)) {
                let outcome = match button {
                    MouseButton::Left => menu.activate(&mut self.settings),
                    MouseButton::Right => menu.adjust(-1, &mut self.settings),
                    _ => Outcome::Stay,
                };
                self.obey(event_loop, outcome);
            }
            return;
        }
        if self.spectacle.is_rolling() {
            self.spectacle.stop();
            return;
        }
        if let Some(drawing) = &mut self.drawing {
            match button {
                MouseButton::Left => drawing.press(),
                MouseButton::Right => self.finish_drawing(),
                _ => {}
            }
            return;
        }
        if !self.captured {
            self.capture(true);
            return;
        }
        // La relecture ne touche pas à la scène.
        if self.playback.is_some() {
            return;
        }
        // Un clic valide les dimensions écrites, puis agit.
        if !self.close_sizes() {
            return;
        }
        let (eye, forward) = (self.camera.eye, self.camera.forward());
        match button {
            MouseButton::Left => {
                // Annule la pose en cours, même pas encore préparée.
                let waiting = self.actions.len();
                self.actions
                    .retain(|action| !matches!(action, Action::Place { .. }));
                if self.placing.take().is_none() && waiting == self.actions.len() {
                    self.message.clear();
                    self.actions.push(Action::Remove { eye, forward });
                }
            }
            MouseButton::Right => {
                self.message.clear();
                // Le second clic valide ; seul le premier se tient.
                self.holding = !self.drilling && !self.is_placing();
                let brush = self.placed_brush();
                self.actions.push(if self.drilling {
                    Action::Drill {
                        brush,
                        eye,
                        forward,
                    }
                } else {
                    Action::Place {
                        brush,
                        eye,
                        forward,
                    }
                });
            }
            MouseButton::Middle => self.actions.push(Action::Pick { eye, forward }),
            _ => {}
        }
    }
}

/// Chiffre ou point d'une touche, sans Maj sur un clavier français. Le point est
/// aussi sur « , », « ; » et « : ».
fn typed(key: KeyCode) -> Option<char> {
    Some(match key {
        KeyCode::Digit0 | KeyCode::Numpad0 => '0',
        KeyCode::Digit1 | KeyCode::Numpad1 => '1',
        KeyCode::Digit2 | KeyCode::Numpad2 => '2',
        KeyCode::Digit3 | KeyCode::Numpad3 => '3',
        KeyCode::Digit4 | KeyCode::Numpad4 => '4',
        KeyCode::Digit5 | KeyCode::Numpad5 => '5',
        KeyCode::Digit6 | KeyCode::Numpad6 => '6',
        KeyCode::Digit7 | KeyCode::Numpad7 => '7',
        KeyCode::Digit8 | KeyCode::Numpad8 => '8',
        KeyCode::Digit9 | KeyCode::Numpad9 => '9',
        KeyCode::KeyM | KeyCode::Comma | KeyCode::Period | KeyCode::NumpadDecimal => '.',
        _ => return None,
    })
}

impl ApplicationHandler for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.graphics.is_some() {
            return;
        }
        match Graphics::new(event_loop) {
            Ok(graphics) => {
                graphics.window.request_redraw();
                self.graphics = Some(graphics);
                self.last = Instant::now();
            }
            Err(error) => {
                self.failure = Some(error.to_string());
                event_loop.exit();
            }
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if let Some(graphics) = &mut self.graphics {
                    graphics.resize(size.width, size.height);
                }
            }
            WindowEvent::Focused(false) => {
                self.keys.clear();
                self.holding = false;
                self.capture(false);
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(key) = event.physical_key {
                    if event.state == ElementState::Pressed {
                        self.keys.insert(key);
                        let arrow = matches!(
                            key,
                            KeyCode::ArrowLeft
                                | KeyCode::ArrowRight
                                | KeyCode::ArrowUp
                                | KeyCode::ArrowDown
                        );
                        // Une flèche tenue fait défiler la température ou la pression,
                        // ou glisser la pièce à poser.
                        let sliding = self.holding && self.is_placing();
                        if !event.repeat || (arrow && (sliding || self.kind == Kind::States)) {
                            self.key(event_loop, key);
                        }
                    } else {
                        self.keys.remove(&key);
                    }
                }
            }
            WindowEvent::MouseInput {
                state: ElementState::Pressed,
                button,
                ..
            } => self.click(event_loop, button),
            WindowEvent::MouseInput {
                state: ElementState::Released,
                button: MouseButton::Left,
                ..
            } => {
                if let Some(drawing) = &mut self.drawing {
                    drawing.release();
                }
            }
            WindowEvent::MouseInput {
                state: ElementState::Released,
                button: MouseButton::Right,
                ..
            } => {
                if std::mem::take(&mut self.holding) {
                    self.actions.push(Action::Release);
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                self.cursor = (position.x, position.y);
                if let (Some(drawing), Some(graphics)) = (&mut self.drawing, &self.graphics) {
                    let size = (graphics.config.width as f32, graphics.config.height as f32);
                    drawing.point(self.cursor, size);
                }
                // Le survol sélectionne.
                if let Some(menu) = &mut self.menu {
                    menu.point(hud::line_at(position.y as f32));
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let turn = match delta {
                    MouseScrollDelta::LineDelta(_, y) => f64::from(y),
                    MouseScrollDelta::PixelDelta(position) => position.y,
                };
                if turn != 0.0 {
                    self.wheel(if turn > 0.0 { 1 } else { -1 });
                }
            }
            WindowEvent::RedrawRequested => {
                self.update();
                if self.failure.is_some() {
                    event_loop.exit();
                    return;
                }
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                let ghost = match &self.placing {
                    _ if self.menu.is_some()
                        || self.playback.is_some()
                        || self.spectacle.is_rolling()
                        || self.drawing.is_some() =>
                    {
                        None
                    }
                    Some(pending) => Some(pending.drawn()),
                    None if self.drilling => self.view.drill_preview(&self.brush, eye, forward),
                    None => self.view.preview(&self.placed_brush(), eye, forward),
                };
                let status = hud::Status {
                    brush: &self.brush,
                    mode: self.mode,
                    drilling: self.drilling,
                    choosing: self.keys.contains(&KeyCode::Tab),
                    placing: self.placing.as_ref(),
                    holding: self.holding,
                    sizes: self.sizes.as_ref(),
                    message: &self.message,
                    help: self.settings.help,
                    stress: self.settings.stress,
                };
                let recording = self.opened.as_ref().unwrap_or(&self.recording);
                let lines = match (&self.menu, &self.playback) {
                    (Some(menu), _) => menu.lines(&self.settings),
                    (None, Some(playback)) => playback.lines(recording, !self.paused),
                    (None, None) if self.spectacle.is_rolling() => {
                        vec!["RALENTI   (UNE TOUCHE OU UN CLIC: REPRENDRE LA MAIN)".into()]
                    }
                    (None, None) => match &self.drawing {
                        Some(drawing) => drawing.lines(),
                        None => hud::lines(&self.view, &status),
                    },
                };
                let (bodies, fragments): (Vec<_>, _) = match &self.playback {
                    Some(playback) => (recording.at(playback.time), recording.meshes()),
                    // Le laboratoire montre l'état calculé, tel quel.
                    None if self.settings.play == Play::Lab => (
                        self.view.drawn(self.settings.stress).collect(),
                        self.view.fragments(),
                    ),
                    None => (
                        self.view
                            .drawn_at(self.settings.stress, |id, position, orientation| {
                                self.glide.place(id, position, orientation)
                            })
                            .collect(),
                        self.view.fragments(),
                    ),
                };
                let camera = self.viewpoint();
                // Une fenêtre redimensionnée demande une photo à sa nouvelle taille.
                if let (Some(photo), Some(graphics)) = (&self.photo, &self.graphics) {
                    self.shoot |= photo.size() != (graphics.config.width, graphics.config.height);
                }
                if std::mem::take(&mut self.shoot)
                    && let Some(graphics) = &self.graphics
                {
                    let size = (graphics.config.width, graphics.config.height);
                    // L'ancienne d'abord : elle occupe les mêmes fils.
                    self.photo = None;
                    match Photo::new(&bodies, fragments, &camera, size, Engine::Card, compute()) {
                        Ok(photo) => self.photo = Some(photo),
                        Err(error) => eprintln!("photo impossible : {error}"),
                    }
                }
                let mut lines = match &self.photo {
                    Some(photo) => photo.lines(),
                    None => lines,
                };
                let light = self.settings.live;
                if let Some(live) = self.graphics.as_ref().and_then(|g| g.live.as_ref())
                    && light
                    && self.photo.is_none()
                    && self.menu.is_none()
                {
                    lines.push(live.line());
                }
                if let Some(graphics) = &self.graphics
                    && !light
                    && self.photo.is_none()
                    && self.menu.is_none()
                    && graphics.pace.part() < 1.0
                {
                    let percent = 100.0 * graphics.pace.part();
                    lines.push(format!("IMAGE REDUITE A {percent:.0} % POUR LA FLUIDITE"));
                }
                let highlight = self.placing.as_ref().filter(|_| ghost.is_some());
                let highlight = highlight.and_then(Pending::highlight);
                if let Some(graphics) = &mut self.graphics {
                    let drawing = self.drawing.as_ref().filter(|_| self.menu.is_none());
                    let aiming = self.menu.is_none()
                        && self.playback.is_none()
                        && !self.spectacle.is_rolling()
                        && drawing.is_none()
                        && self.photo.is_none();
                    let text = (&lines[..], aiming);
                    graphics.show(self.photo.as_mut());
                    graphics.light = light;
                    let added = (ghost, highlight);
                    if let Err(error) =
                        graphics.draw(&bodies, fragments, &camera, added, text, drawing)
                    {
                        eprintln!("lumière en direct impossible : {error}");
                        self.settings.live = false;
                        self.message = "LUMIERE EN DIRECT IMPOSSIBLE".into();
                    }
                    graphics.window.request_redraw();
                }
                self.frames += 1;
                if self.frame_limit.is_some_and(|limit| self.frames >= limit) {
                    println!("{} images affichées", self.frames);
                    if let Some(live) = self.graphics.as_ref().and_then(|g| g.live.as_ref()) {
                        println!("{}", live.line());
                    }
                    event_loop.exit();
                }
            }
            _ => {}
        }
    }

    fn device_event(&mut self, _: &ActiveEventLoop, _: DeviceId, event: DeviceEvent) {
        if let DeviceEvent::MouseMotion { delta: (dx, dy) } = event
            && self.captured
            && self.photo.is_none()
            && !self.spectacle.is_rolling()
        {
            self.camera.look(dx, dy);
        }
    }
}

pub fn run(kind: Kind, frame_limit: Option<u64>, live: bool) -> Result<(), Box<dyn Error>> {
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut scene = Scene::new(kind)?;
    let camera = Camera::new();
    scene.set_player(Some(camera.eye))?;
    let mut app = App {
        graphics: None,
        kind,
        view: scene.view(),
        glide: Glide::default(),
        physics: Worker::new(scene)?,
        actions: Vec::new(),
        camera,
        spectacle: Spectacle::new(),
        speed: 1.0,
        brush: Brush::default(),
        mode: Mode::Form,
        placing: None,
        holding: false,
        sizes: None,
        drilling: false,
        drawing: None,
        last_fixing: Fixing::Resting,
        message: String::new(),
        settings: Settings {
            live,
            ..Settings::default()
        },
        speaker: Speaker::open(Settings::default().sound)
            .map_err(|error| eprintln!("pas de son : {error}"))
            .ok(),
        menu: Some(Menu::new(Page::Home).with_scene(kind)),
        cursor: (0.0, 0.0),
        recording: Recording::default(),
        playback: None,
        opened: None,
        photo: None,
        shoot: false,
        entered: false,
        solid: true,
        keys: HashSet::new(),
        captured: false,
        paused: false,
        last: Instant::now(),
        pending: 0.0,
        slow: false,
        frames: 0,
        frame_limit,
        report: Instant::now(),
        report_frames: 0,
        step_time: 0.0,
        steps: 0,
        failure: None,
    };
    event_loop.run_app(&mut app)?;
    match app.failure {
        Some(failure) => Err(failure.into()),
        None => Ok(()),
    }
}
