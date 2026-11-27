//! Fenêtre, entrées et boucle : la physique avance à pas fixe, l'affichage à sa
//! propre cadence.

use std::collections::HashSet;
use std::error::Error;
use std::sync::Arc;
use std::time::Instant;

use winit::application::ApplicationHandler;
use winit::event::{
    DeviceEvent, DeviceId, ElementState, MouseButton, MouseScrollDelta, WindowEvent,
};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{KeyCode, PhysicalKey};
use winit::window::{CursorGrabMode, Window, WindowId};

use physics_structures::Fixing;

use crate::build::{Brush, Mode};
use crate::camera::Camera;
use crate::hud;
use crate::render::{Frame, Renderer};
use crate::scene::{Drawn, Kind, Pending, Scene, TIME_STEP};

/// Au-delà, la simulation ralentit au lieu de bloquer l'affichage.
const MAX_STEPS_PER_FRAME: u32 = 3;

struct Graphics {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    renderer: Renderer,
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
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default()))?;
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

    fn draw(
        &mut self,
        scene: &Scene,
        camera: &Camera,
        ghost: Option<Drawn>,
        stress: bool,
        lines: &[String],
    ) {
        use wgpu::CurrentSurfaceTexture as Current;
        let frame = match self.surface.get_current_texture() {
            Current::Success(frame) | Current::Suboptimal(frame) => frame,
            Current::Outdated | Current::Lost => {
                self.surface.configure(&self.device, &self.config);
                return;
            }
            _ => return,
        };
        let view = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        let bodies: Vec<_> = scene.drawn(stress).collect();
        self.renderer
            .sync(&self.device, &self.queue, scene.fragments());
        let size = (self.config.width, self.config.height);
        let (width, height) = (size.0 as f32, size.1 as f32);
        let quads = hud::layout(lines, width, height);
        let content = Frame {
            view_projection: camera.view_projection(width / height),
            bodies: &bodies,
            ghost,
            quads: &quads,
            size,
        };
        self.renderer
            .draw(&self.queue, &mut encoder, &view, &content);
        self.queue.submit([encoder.finish()]);
        self.window.pre_present_notify();
        self.queue.present(frame);
    }
}

struct App {
    graphics: Option<Graphics>,
    kind: Kind,
    scene: Scene,
    camera: Camera,
    brush: Brush,
    mode: Mode,
    /// Pose en attente du choix de la fixation.
    placing: Option<Pending>,
    /// Dernière fixation choisie, proposée d'abord.
    last_fixing: Fixing,
    /// Dernier refus ou dernière rupture.
    message: String,
    help: bool,
    stress: bool,
    keys: HashSet<KeyCode>,
    captured: bool,
    paused: bool,
    last: Instant,
    /// Temps réel pas encore simulé.
    pending: f64,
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
    fn load(&mut self, kind: Kind) {
        match Scene::new(kind) {
            Ok(scene) => {
                self.scene = scene;
                self.placing = None;
                self.message.clear();
                self.kind = kind;
            }
            Err(error) => eprintln!("scène impossible : {error}"),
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

    fn pressed(&self, key: KeyCode) -> f64 {
        if self.keys.contains(&key) { 1.0 } else { 0.0 }
    }

    fn update(&mut self) {
        let now = Instant::now();
        let elapsed = (now - self.last).as_secs_f64().min(0.1);
        self.last = now;

        // Positions physiques des touches : ZQSD sur un clavier français.
        let speed = 3.0 * elapsed;
        self.camera.walk(
            (self.pressed(KeyCode::KeyW) - self.pressed(KeyCode::KeyS)) * speed,
            (self.pressed(KeyCode::KeyD) - self.pressed(KeyCode::KeyA)) * speed,
            (self.pressed(KeyCode::Space) - self.pressed(KeyCode::ShiftLeft)) * speed,
        );

        if !self.paused {
            self.pending += elapsed;
        }
        let mut done = 0;
        while self.pending >= TIME_STEP && done < MAX_STEPS_PER_FRAME {
            let start = Instant::now();
            if let Err(error) = self.scene.step() {
                eprintln!("simulation arrêtée : {error}. Scène rechargée.");
                self.load(self.kind);
            }
            self.step_time += start.elapsed().as_secs_f64();
            if let Some(broken) = self.scene.take_broken() {
                self.message = broken;
            }
            self.steps += 1;
            self.pending -= TIME_STEP;
            done += 1;
        }
        if done == MAX_STEPS_PER_FRAME {
            self.pending = 0.0;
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
                    "SPAGE — {} — {} corps — {:.0} images/s — physique {step:.1} ms/pas, {state}",
                    self.kind.name(),
                    self.scene.len(),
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
        match key {
            KeyCode::Escape if self.placing.is_some() => self.placing = None,
            KeyCode::Escape if self.captured => self.capture(false),
            KeyCode::Escape => event_loop.exit(),
            KeyCode::KeyP => self.paused = !self.paused,
            KeyCode::Backspace => self.load(self.kind),
            KeyCode::Digit1 => self.load(Kind::Wall),
            KeyCode::Digit2 => self.load(Kind::Tower),
            KeyCode::Digit3 => self.load(Kind::Shapes),
            KeyCode::Digit4 => self.load(Kind::Site),
            // Touches à la même place en AZERTY et en QWERTY.
            KeyCode::KeyG => self.brush.snap = !self.brush.snap,
            KeyCode::KeyH => self.help = !self.help,
            KeyCode::KeyX => self.stress = !self.stress,
            KeyCode::KeyF => {
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                if let Err(error) = self.scene.throw_ball(eye, forward) {
                    eprintln!("action refusée : {error}");
                }
            }
            _ => {}
        }
    }

    /// Molette : choisit la fixation, le mode (Tab maintenu) ou le réglage.
    fn wheel(&mut self, notches: i32) {
        if let Some(pending) = &mut self.placing {
            // Vers le bas : élément suivant de la liste.
            pending.turn(-notches);
        } else if self.keys.contains(&KeyCode::Tab) {
            self.mode = self.mode.step(-notches);
        } else {
            self.brush.adjust(self.mode, notches);
        }
    }

    fn confirm(&mut self, pending: Pending) {
        self.last_fixing = pending.fixing();
        if let Err(error) = self.scene.confirm(pending) {
            eprintln!("pose refusée : {error}");
        }
    }

    fn click(&mut self, button: MouseButton) {
        if !self.captured {
            self.capture(true);
            return;
        }
        let (eye, forward) = (self.camera.eye, self.camera.forward());
        match button {
            MouseButton::Left if self.placing.is_some() => self.placing = None,
            MouseButton::Left => {
                self.message.clear();
                if let Err(error) = self.scene.remove(eye, forward) {
                    eprintln!("retrait refusé : {error}");
                }
            }
            MouseButton::Right => {
                self.message.clear();
                if let Some(pending) = self.placing.take() {
                    self.confirm(pending);
                    return;
                }
                match self.scene.prepare(&self.brush, eye, forward) {
                    Ok(Ok(mut pending)) => {
                        pending.prefer(self.last_fixing);
                        // Sans choix à faire, la pose est immédiate.
                        if pending.choices.len() > 1 {
                            self.placing = Some(pending);
                        } else {
                            self.confirm(pending);
                        }
                    }
                    Ok(Err(refusal)) => self.message = refusal.message().into(),
                    Err(error) => eprintln!("pose refusée : {error}"),
                }
            }
            MouseButton::Middle => {
                if let Some(brush) = self.scene.pick(eye, forward) {
                    self.brush = brush;
                }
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
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if let Some(graphics) = &mut self.graphics {
                    graphics.resize(size.width, size.height);
                }
            }
            WindowEvent::Focused(false) => {
                self.keys.clear();
                self.capture(false);
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(key) = event.physical_key {
                    if event.state == ElementState::Pressed {
                        self.keys.insert(key);
                        if !event.repeat {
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
            } => self.click(button),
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
                let (eye, forward) = (self.camera.eye, self.camera.forward());
                let ghost = match &self.placing {
                    Some(pending) => Some(pending.drawn()),
                    None => self.scene.preview(&self.brush, eye, forward),
                };
                let status = hud::Status {
                    brush: &self.brush,
                    mode: self.mode,
                    choosing: self.keys.contains(&KeyCode::Tab),
                    fixing: self
                        .placing
                        .as_ref()
                        .map(|p| (p.fixing(), p.choices.as_slice())),
                    message: &self.message,
                    help: self.help,
                    stress: self.stress,
                };
                let lines = hud::lines(&self.scene, &status);
                if let Some(graphics) = &mut self.graphics {
                    graphics.draw(&self.scene, &self.camera, ghost, self.stress, &lines);
                    graphics.window.request_redraw();
                }
                self.frames += 1;
                if self.frame_limit.is_some_and(|limit| self.frames >= limit) {
                    println!("{} images affichées", self.frames);
                    event_loop.exit();
                }
            }
            _ => {}
        }
    }

    fn device_event(&mut self, _: &ActiveEventLoop, _: DeviceId, event: DeviceEvent) {
        if let DeviceEvent::MouseMotion { delta: (dx, dy) } = event
            && self.captured
        {
            self.camera.look(dx, dy);
        }
    }
}

pub fn run(kind: Kind, frame_limit: Option<u64>) -> Result<(), Box<dyn Error>> {
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut app = App {
        graphics: None,
        kind,
        scene: Scene::new(kind)?,
        camera: Camera::new(),
        brush: Brush::default(),
        mode: Mode::Form,
        placing: None,
        last_fixing: Fixing::Resting,
        message: String::new(),
        help: true,
        stress: false,
        keys: HashSet::new(),
        captured: false,
        paused: false,
        last: Instant::now(),
        pending: 0.0,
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
