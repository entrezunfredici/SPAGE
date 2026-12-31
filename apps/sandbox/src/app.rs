//! Fenêtre, entrées et boucle : la physique avance à pas fixe sur son fil,
//! l'affichage à sa propre cadence.

use std::collections::{BTreeMap, HashSet};
use std::error::Error;
use std::f64::consts::TAU;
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

use crate::build::{Brush, Mesh, Mode};
use crate::camera::Camera;
use crate::creations::{Created, Poured};
use crate::glide::Glide;
use crate::hud;
use crate::live::Live;
use crate::menu::{Item, Menu, Outcome, Page};
use crate::mesh::Vertex;
use crate::objects::{self, Gadget};
use crate::pace::Pace;
use crate::photo::{Engine, Photo};
use crate::physics::{BATCH, Lost, Worker};
use crate::player::{self, LOWEST_EYE};
use crate::render::{Frame, Renderer};
use crate::replay::{Playback, Recording};
use crate::scene::flood::FLOOD_MESH;
use crate::scene::{
    Drawn, Kind, MoleculeEdit, NOTCH, Pending, Refusal, Scene, TIME_STEP, View, Visual, compute,
};
use crate::settings::{Play, Precision, Settings};
use crate::sizes::{Answer, Sizes};
use crate::sketch::Drawing;
use crate::sound::{Ear, Speaker};
use crate::spectacle::Spectacle;
use crate::storage::{self, Saved, Scenario};
use crate::workshop::{Atelier, Exit, PIECES};

/// Pas lancés à la fois quand la physique ne suit pas le temps réel : la simulation
/// ralentit au lieu de bloquer l'affichage.
const MAX_STEPS_PER_FRAME: u32 = 3;
/// Au-delà de ce temps de calcul d'un pas, en s, un seul pas est lancé à la
/// fois : l'image suit chaque pas au lieu d'un sur trois.
const SLOW_STEP: f64 = 0.05;
const FLOOD: Mesh = Mesh::Fragment(FLOOD_MESH);
/// Le chalumeau tenu donne un coup tous les tant de secondes.
const TORCH_PAUSE: f64 = 0.25;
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
    /// Pose, inverse ou retire un moteur sur la pièce visée.
    Motor {
        eye: DVec3,
        forward: DVec3,
    },
    /// Poser un objet de l'inventaire, tourné de cet angle.
    Assemble {
        gadget: Arc<Gadget>,
        turn: f64,
        eye: DVec3,
        forward: DVec3,
    },
    /// Faire un objet de la construction visée.
    Capture {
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
    TrueHeat(bool),
    /// Crans de température et de pression des échantillons.
    Adjust(i32, i32),
    Molecule(MoleculeEdit),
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
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .ok_or("surface incompatible avec la carte graphique")?;
        // Le mode par défaut d'un pilote peut dépasser le rythme de l'écran : ces images que
        // personne ne voit ralentissent la physique, surtout si la carte graphique est dans
        // le processeur.
        config.present_mode = wgpu::PresentMode::AutoVsync;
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
        (ghosts, marks): (&[Drawn], Vec<Drawn>),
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
        // S'ajoutent à la lumière en direct : les flammes et la fumée, dont elle ferait du
        // verre, et l'eau versée, si mince qu'elle y serait sombre ou invisible.
        let added = |body: &Drawn| matches!(body.visual.mesh, Mesh::Puff | FLOOD);
        // Sans la lumière en direct, tout est affiché tel quel : rien à trier.
        let (mut shown, solid): (Vec<Drawn>, Vec<Drawn>) = if light {
            (bodies.iter()).partition(|body| added(body))
        } else {
            Default::default()
        };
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
                &solid,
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
        shown.extend(marks);
        let content = Frame {
            view_projection: camera.view_projection(width / height),
            eye: camera.eye,
            bodies: &shown,
            ghosts,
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
    /// Ce que verse la lance : de l'eau, ou le dernier liquide créé.
    liquid: Poured,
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
    /// Inventaire ouvert en dernier : chaque objet, et son fichier s'il est du joueur.
    shelf: Vec<(Arc<Gadget>, Option<String>)>,
    /// L'atelier, gardé tel qu'on l'a laissé.
    atelier: Option<Box<Atelier>>,
    /// L'atelier est à l'écran : la partie attend.
    modeling: bool,
    /// Objet en main, et son angle autour de la verticale.
    carried: Option<(Arc<Gadget>, f64)>,
    /// Objet du joueur en attente de son nom.
    naming: Option<Gadget>,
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
    /// Durée de calcul d'un pas, en s, d'après les derniers.
    cost: f64,
    /// Temps depuis le dernier coup du chalumeau tenu, en s.
    torched: f64,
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
                    scene.set_true_heat(self.settings.true_heat);
                    self.camera = Camera::for_scene(kind);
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
            Action::Assemble {
                gadget,
                turn,
                eye,
                forward,
            } => match scene.place_gadget(&gadget, (turn, self.brush.snap), eye, forward) {
                Ok(Ok(())) => {}
                Ok(Err(refusal)) => self.message = refusal.message().into(),
                Err(error) => eprintln!("objet refusé : {error}"),
            },
            Action::Capture { eye, forward } => match scene.capture(eye, forward) {
                Ok((gadget, broken)) => {
                    self.message = format!("{} PIECES", gadget.len());
                    if broken > 0 {
                        self.message += &format!("   ({broken} CASSEES, LAISSEES)");
                    }
                    self.naming = Some(gadget);
                }
                Err(refusal) => self.message = refusal.into(),
            },
            Action::Motor { eye, forward } => self.message = scene.motor(eye, forward).into(),
            Action::Torch { eye, forward } => self.message = scene.torch(eye, forward).into(),
            Action::Explode { eye, forward } => match scene.explode(eye, forward) {
                Ok(true) => {}
                Ok(false) => self.message = Refusal::NoTarget.message().into(),
                Err(error) => eprintln!("explosion refusée : {error}"),
            },
            Action::Precision(precision) => scene.set_precision(precision),
            Action::Eco(eco) => scene.set_eco(eco),
            Action::TrueHeat(real) => scene.set_true_heat(real),
            Action::Adjust(warmer, tighter) => scene.adjust(warmer, tighter),
            Action::Molecule(edit) => {
                let (message, created) = scene.molecule(edit);
                self.message = message;
                match created {
                    Some(Created::Solid(material)) => self.brush.material = material,
                    Some(Created::Liquid(liquid)) => self.liquid = liquid,
                    None => {}
                }
            }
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
                    self.camera = Camera::for_scene(scenario.kind);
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

    /// Ouvre l'inventaire d'objets : ceux fournis, puis ceux du joueur.
    fn open_shelf(&mut self) {
        self.capture(false);
        self.keys.clear();
        self.placing = None;
        let mut items = Vec::new();
        self.shelf.clear();
        for entry in objects::catalog() {
            items.push(Item {
                family: entry.family,
                name: entry.gadget.name.clone(),
                about: entry.about.into(),
                own: false,
            });
            self.shelf.push((entry.gadget, None));
        }
        for (file, gadget) in storage::objects(Path::new(storage::OBJECTS)) {
            items.push(Item {
                family: "A MOI",
                name: gadget.name.clone(),
                about: format!("{} PIECES", gadget.len()),
                own: true,
            });
            self.shelf.push((gadget.into(), Some(file)));
        }
        self.menu = Some(Menu::objects(items));
    }

    /// Le nom d'un objet s'écrit au clavier ; tout le reste attend.
    fn naming_key(&mut self, key: KeyCode, text: Option<&str>) {
        let Some(gadget) = &mut self.naming else {
            return;
        };
        match key {
            KeyCode::Escape => {
                self.naming = None;
                self.message = "OBJET NON ENREGISTRE".into();
            }
            KeyCode::Backspace => {
                gadget.name.pop();
            }
            KeyCode::Enter | KeyCode::NumpadEnter if gadget.name.trim().is_empty() => {
                self.message = "UN NOM, D ABORD".into();
            }
            KeyCode::Enter | KeyCode::NumpadEnter => {
                gadget.name = gadget.name.trim().into();
                match storage::save_object(Path::new(storage::OBJECTS), gadget) {
                    Ok(file) => {
                        self.message =
                            format!("ENREGISTRE: {}   (Y: INVENTAIRE)", file.to_uppercase());
                        self.naming = None;
                    }
                    Err(error) => {
                        eprintln!("objet non enregistré : {error}");
                        self.message = "ECHEC DE L ENREGISTREMENT".into();
                    }
                }
            }
            _ => gadget.name = objects::clean(&(gadget.name.clone() + text.unwrap_or(""))),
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
        // On entre en jeu sans touche restée enfoncée.
        if grabbed && !self.captured {
            self.keys.clear();
        }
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
            Outcome::Heat => (self.actions).push(Action::TrueHeat(self.settings.true_heat)),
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
            Outcome::Capture => {
                self.menu = None;
                self.capture(true);
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Capture { eye, forward });
            }
            Outcome::Take(rank) => {
                self.carried = Some((self.shelf[rank].0.clone(), 0.0));
                self.drilling = false;
                self.menu = None;
                self.message.clear();
                self.capture(true);
            }
            Outcome::Discard(rank) => {
                let file = self.shelf[rank].1.clone();
                let done =
                    file.map(|file| storage::remove_object(storage::OBJECTS.as_ref(), &file));
                self.open_shelf();
                if let Some(Err(error)) = done {
                    eprintln!("objet non effacé : {error}");
                    self.say("ECHEC DE L EFFACEMENT".into());
                }
            }
            Outcome::Settings => self.open(Page::Settings),
            Outcome::Workshop => self.open_workshop(),
            Outcome::Open(file) => self.open_file(&file),
            Outcome::Home => {
                self.entered = false;
                self.open(Page::Home);
            }
            Outcome::Quit => event_loop.exit(),
        }
    }

    fn open_workshop(&mut self) {
        self.capture(false);
        self.keys.clear();
        self.placing = None;
        self.drawing = None;
        self.sizes = None;
        self.menu = None;
        self.modeling = true;
        self.atelier
            .get_or_insert_with(|| Box::new(Atelier::new(PIECES.into(), storage::OBJECTS.into())));
    }

    /// Revient à la partie, l'objet enregistré en main, ou à l'accueil s'il n'y en a pas.
    fn close_workshop(&mut self) {
        self.modeling = false;
        self.keys.clear();
        if let Some(gadget) = self.atelier.as_mut().and_then(|a| a.take_saved()) {
            self.carried = Some((Arc::new(gadget), 0.0));
            self.drilling = false;
        }
        if self.entered {
            self.message.clear();
        } else {
            self.open(Page::Home);
        }
    }

    /// Les entrées de la fenêtre quand l'atelier est à l'écran ; vrai si elles sont prises.
    fn workshop_event(&mut self, event: &WindowEvent) -> bool {
        let Some(atelier) = &mut self.atelier else {
            return false;
        };
        let size = self.graphics.as_ref().map_or((1.0, 1.0), |graphics| {
            (graphics.config.width as f32, graphics.config.height as f32)
        });
        match event {
            WindowEvent::KeyboardInput {
                event,
                is_synthetic,
                ..
            } => {
                let PhysicalKey::Code(key) = event.physical_key else {
                    return true;
                };
                if event.state != ElementState::Pressed {
                    self.keys.remove(&key);
                    return true;
                }
                if *is_synthetic {
                    return true;
                }
                self.keys.insert(key);
                // Une flèche tenue continue de déplacer ou de régler.
                let repeated = matches!(
                    key,
                    KeyCode::ArrowLeft
                        | KeyCode::ArrowRight
                        | KeyCode::ArrowUp
                        | KeyCode::ArrowDown
                        | KeyCode::Space
                        | KeyCode::ShiftLeft
                        | KeyCode::Backspace
                );
                if (!event.repeat || repeated)
                    && atelier.key(key, event.text.as_deref(), &self.keys) == Exit::Leave
                {
                    self.close_workshop();
                }
            }
            WindowEvent::MouseInput { state, button, .. } => {
                if *state == ElementState::Pressed {
                    atelier.press(*button);
                } else {
                    atelier.release(*button);
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                self.cursor = (position.x, position.y);
                atelier.point(self.cursor, size);
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let turn = match delta {
                    MouseScrollDelta::LineDelta(_, y) => f64::from(*y),
                    MouseScrollDelta::PixelDelta(position) => position.y,
                };
                if turn != 0.0 {
                    atelier.wheel(if turn > 0.0 { 1 } else { -1 }, &self.keys);
                }
            }
            WindowEvent::RedrawRequested => {
                let picture = atelier.picture();
                if let Some(graphics) = &mut self.graphics {
                    graphics.show(None);
                    graphics.light = false;
                    let text = (&picture.lines[..], false);
                    if let Err(error) = graphics.draw(
                        &picture.bodies,
                        &picture.fragments,
                        &picture.camera,
                        (&picture.ghosts, Vec::new()),
                        text,
                        atelier.drawing.as_ref(),
                    ) {
                        eprintln!("atelier : {error}");
                    }
                    graphics.window.request_redraw();
                }
                // Le temps de la partie ne s'écoule pas.
                self.last = Instant::now();
                self.pending = 0.0;
                self.frames += 1;
                if self.frame_limit.is_some_and(|limit| self.frames >= limit) {
                    println!("{} images affichées", self.frames);
                    return false;
                }
            }
            _ => return false,
        }
        true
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
            KeyCode::Escape | KeyCode::KeyY if menu.page == Page::Objects => Outcome::Resume,
            KeyCode::Delete => menu.discard(),
            KeyCode::Escape => Outcome::Quit,
            _ => Outcome::Stay,
        };
        self.menu = Some(menu);
        self.obey(event_loop, outcome);
    }

    /// Vrai si le joueur se sert de l'outil de cette touche, tenue.
    fn using(&self, key: KeyCode) -> bool {
        self.keys.contains(&key)
            && self.captured
            && self.menu.is_none()
            && self.playback.is_none()
            && self.drawing.is_none()
            && self.sizes.is_none()
    }

    /// Traits de la grille là où la pièce sera posée.
    fn grid(&self, eye: DVec3, forward: DVec3) -> Vec<Drawn> {
        let Some((point, normal)) = self.view.target(eye, forward) else {
            return Vec::new();
        };
        (self.brush.grid(point, normal).into_iter())
            .map(|(position, orientation, scale, metre)| Drawn {
                position,
                orientation,
                visual: Visual {
                    mesh: Mesh::Cube,
                    scale,
                    color: if metre { [1.0, 0.85, 0.2] } else { [0.9; 3] },
                    opacity: 1.0,
                    material: None,
                },
            })
            .collect()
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
            if report.steps > 0 {
                self.cost = report.seconds / f64::from(report.steps);
            }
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
        let pouring = self.using(KeyCode::KeyJ);
        let hose = pouring.then(|| (self.camera.eye, self.camera.forward()));
        if self.playback.is_none()
            && let Some(scene) = self.physics.scene()
        {
            scene.steer(self.camera.eye);
            scene.fill_hose(self.liquid);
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
        self.physics
            .start(due(&mut self.pending, self.cost, self.speed))
    }

    fn update(&mut self) {
        let now = Instant::now();
        let elapsed = (now - self.last).as_secs_f64().min(0.1);
        self.last = now;

        if self.menu.is_some() {
            // Une touche du menu ne fait pas marcher en le quittant.
            self.keys.clear();
        }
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
        let vigor = if self.solid { self.view.vigor() } else { 1.0 };
        let speed = if running { 6.0 } else { 3.0 } * vigor * time;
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
        if self.using(KeyCode::KeyK) {
            self.torched += elapsed;
            if self.torched >= TORCH_PAUSE {
                self.torched = 0.0;
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Torch { eye, forward });
            }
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
                    "SPAGE — {} — précision {}/{} — {} — {} corps dont {} fixes et {} endormis — {:.0} images/s — physique {step:.1} ms/pas, {state}",
                    self.settings.play.name().to_lowercase(),
                    self.settings.precision.level(),
                    Precision::LEVELS,
                    self.kind.name(),
                    self.view.len(),
                    self.view.fixed(),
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
        if self.kind == Kind::Molecule
            && let Some(edit) = molecule_key(key)
        {
            self.actions.push(Action::Molecule(edit));
            return;
        }
        match key {
            KeyCode::Escape if self.placing.is_some() => self.placing = None,
            KeyCode::Tab => {
                if let Some(pending) = &mut self.placing {
                    pending.next_contact();
                }
            }
            KeyCode::Escape if self.carried.is_some() => self.carried = None,
            KeyCode::KeyY => self.open_shelf(),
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
                self.carried = None;
                self.message.clear();
                self.drawing = Some(Drawing::new(&self.brush));
                self.capture(false);
            }
            KeyCode::KeyB if !self.is_placing() => {
                self.carried = None;
                self.drilling = !self.drilling;
                self.message.clear();
            }
            KeyCode::KeyT if self.brush.is_fixed() => {
                self.message = "TAILLE FIXE : C POUR LA CHANGER DANS LE DESSIN".into();
            }
            KeyCode::KeyT if !self.is_placing() => {
                self.carried = None;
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
                self.torched = 0.0;
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Torch { eye, forward });
            }
            KeyCode::KeyU => {
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                self.actions.push(Action::Motor { eye, forward });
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
        let Some(drawing) = &mut self.drawing else {
            return;
        };
        match drawing.key(key) {
            Answer::Stay => {}
            Answer::Finish => self.finish_drawing(),
            Answer::Cancel => {
                self.drawing = None;
                self.capture(true);
            }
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
        match sizes.key(key, &mut self.brush) {
            Answer::Stay => {}
            Answer::Finish => {
                self.close_sizes();
            }
            Answer::Cancel => {
                self.brush = sizes.before();
                self.sizes = None;
                self.message.clear();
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
        } else if let Some((_, turn)) = &mut self.carried {
            *turn = (*turn + f64::from(notches) * NOTCH).rem_euclid(TAU);
        } else if self.keys.contains(&KeyCode::Tab) {
            self.mode = self.mode.step(-notches);
        } else {
            self.brush.adjust(self.mode, notches);
        }
    }

    fn click(&mut self, event_loop: &ActiveEventLoop, button: MouseButton) {
        if self.photo.is_some() || self.naming.is_some() {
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
            MouseButton::Right if self.carried.is_some() && !self.is_placing() => {
                self.message.clear();
                if let Some((gadget, turn)) = self.carried.clone() {
                    self.actions.push(Action::Assemble {
                        gadget,
                        turn,
                        eye,
                        forward,
                    });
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
            MouseButton::Middle => {
                self.carried = None;
                self.actions.push(Action::Pick { eye, forward });
            }
            _ => {}
        }
    }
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
        if self.modeling {
            if self.workshop_event(&event) {
                return;
            }
            if matches!(event, WindowEvent::RedrawRequested) {
                event_loop.exit();
                return;
            }
        }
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
            // Une touche déjà tenue quand la fenêtre s'ouvre était pour un autre programme : le
            // personnage ne doit pas partir tout seul.
            WindowEvent::KeyboardInput {
                event,
                is_synthetic: true,
                ..
            } if event.state == ElementState::Pressed => {}
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(key) = event.physical_key {
                    if self.naming.is_some() && self.menu.is_none() {
                        self.keys.remove(&key);
                        if event.state == ElementState::Pressed {
                            self.naming_key(key, event.text.as_deref());
                        }
                    } else if event.state == ElementState::Pressed {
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
                        let upright = matches!(key, KeyCode::ArrowUp | KeyCode::ArrowDown);
                        let scrolling =
                            self.kind == Kind::States || (self.kind == Kind::Machine && upright);
                        if !event.repeat || (arrow && (sliding || scrolling)) {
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
                let mut ghosts = Vec::new();
                let ghost = match &self.placing {
                    _ if self.menu.is_some()
                        || self.playback.is_some()
                        || self.spectacle.is_rolling()
                        || self.drawing.is_some() =>
                    {
                        None
                    }
                    // La pièce à poser cacherait ce que vise le jet ou le chalumeau.
                    _ if self.using(KeyCode::KeyJ) || self.using(KeyCode::KeyK) => None,
                    _ if self.naming.is_some() => None,
                    Some(pending) => Some(pending.drawn()),
                    None if let Some((gadget, turn)) = &self.carried => {
                        let how = (*turn, self.brush.snap);
                        ghosts = self.view.preview_gadget(gadget, how, eye, forward);
                        None
                    }
                    None if self.drilling => self.view.drill_preview(&self.brush, eye, forward),
                    None => self.view.preview(&self.placed_brush(), eye, forward),
                };
                ghosts.extend(ghost);
                let status = hud::Status {
                    brush: &self.brush,
                    mode: self.mode,
                    drilling: self.drilling,
                    choosing: self.keys.contains(&KeyCode::Tab),
                    placing: self.placing.as_ref(),
                    holding: self.holding,
                    carried: (self.carried.as_ref())
                        .map(|(gadget, turn)| (&*gadget.name, gadget.len(), turn.to_degrees())),
                    naming: self.naming.as_ref().map(|gadget| &*gadget.name),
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
                let mut marks = Vec::from_iter(highlight.and_then(Pending::highlight));
                if ghost.is_some() && self.photo.is_none() {
                    marks.extend(self.grid(eye, forward));
                }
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
                    let added = (&ghosts[..], marks);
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

/// Touches de la scène `molecule`, toutes à la même place en AZERTY et en QWERTY.
fn molecule_key(key: KeyCode) -> Option<MoleculeEdit> {
    Some(match key {
        KeyCode::KeyN => MoleculeEdit::Add,
        KeyCode::KeyF => MoleculeEdit::AddFree,
        KeyCode::KeyX => MoleculeEdit::Remove,
        KeyCode::KeyV => MoleculeEdit::Mark,
        KeyCode::KeyL => MoleculeEdit::Link,
        KeyCode::KeyB => MoleculeEdit::Order,
        KeyCode::KeyT => MoleculeEdit::Heat,
        KeyCode::KeyG => MoleculeEdit::Next,
        KeyCode::KeyC => MoleculeEdit::Clear,
        KeyCode::KeyU => MoleculeEdit::Charge,
        KeyCode::KeyE => MoleculeEdit::Hydrogens,
        KeyCode::KeyR => MoleculeEdit::React,
        KeyCode::Enter | KeyCode::NumpadEnter => MoleculeEdit::Create,
        _ => return None,
    })
}

/// Pas à lancer pour le temps `pending` (s) pas encore simulé, qui en est retiré. `cost` :
/// durée de calcul d'un pas (s) ; `speed` : temps simulé voulu par seconde réelle.
///
/// Entre deux envois, le calcul attend l'image suivante. Une physique assez rapide reçoit donc
/// tout ce qui est dû, tant que cela tient dans [`BATCH`] : ce retard se rattrape. Une
/// physique trop lente l'oublie.
fn due(pending: &mut f64, cost: f64, speed: f64) -> u32 {
    let most = if cost > SLOW_STEP {
        1
    } else if cost * speed < TIME_STEP {
        ((BATCH / cost.max(1e-4)) as u32).max(MAX_STEPS_PER_FRAME)
    } else {
        MAX_STEPS_PER_FRAME
    };
    let mut steps = 0;
    while *pending >= TIME_STEP && steps < most {
        *pending -= TIME_STEP;
        steps += 1;
    }
    if steps == most {
        *pending = 0.0;
    }
    steps
}

pub fn run(
    kind: Kind,
    frame_limit: Option<u64>,
    live: bool,
    workshop: bool,
) -> Result<(), Box<dyn Error>> {
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut scene = Scene::new(kind)?;
    let camera = Camera::for_scene(kind);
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
        liquid: Poured::WATER,
        mode: Mode::Form,
        placing: None,
        holding: false,
        sizes: None,
        drilling: false,
        drawing: None,
        shelf: Vec::new(),
        atelier: None,
        modeling: false,
        carried: None,
        naming: None,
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
        cost: 0.0,
        torched: 0.0,
        frames: 0,
        frame_limit,
        report: Instant::now(),
        report_frames: 0,
        step_time: 0.0,
        steps: 0,
        failure: None,
    };
    if workshop {
        app.open_workshop();
    }
    event_loop.run_app(&mut app)?;
    match app.failure {
        Some(failure) => Err(failure.into()),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Part du temps réel simulée quand un pas se calcule en `cost` s et une image dure
    /// `frame` s : le calcul ne reprend qu'à l'image qui suit sa fin.
    fn pace(cost: f64, frame: f64) -> f64 {
        let (mut pending, mut free, mut done) = (0.0, 0.0, 0);
        let frames = (20.0 / frame) as u32;
        for k in 0..frames {
            let now = f64::from(k) * frame;
            pending += frame;
            if now >= free {
                let steps = due(&mut pending, cost, 1.0);
                done += steps;
                free = now + f64::from(steps) * cost;
            }
        }
        f64::from(done) * TIME_STEP / (f64::from(frames) * frame)
    }

    #[test]
    fn a_physics_faster_than_time_keeps_up_at_any_frame_rate() {
        for frame in [1.0 / 160.0, 1.0 / 60.0, 1.0 / 30.0, 1.0 / 13.0] {
            for cost in [1e-3, 4e-3, 7e-3] {
                let pace = pace(cost, frame);
                assert!(pace > 0.95, "{pace} pour {cost} s et {frame} s");
            }
        }
        // Trop lente, elle ralentit sans allonger ses envois.
        let mut pending = 1.0;
        assert_eq!(due(&mut pending, 0.02, 1.0), MAX_STEPS_PER_FRAME);
        assert_eq!(pending, 0.0);
        assert_eq!(due(&mut 1.0, 0.06, 1.0), 1);
    }
}
