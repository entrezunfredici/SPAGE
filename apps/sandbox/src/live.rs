//! Lumière en direct : la scène en mouvement, éclairée par les parcours de la photo
//! (`tracer.wgsl`), un par pixel et par image, puis débruitée (`live.wgsl`).
//!
//! Débruitage dans l'esprit de SVGF (Schied et al., 2017) : chaque pixel garde la
//! moyenne des images où l'on voyait le même endroit, puis un filtre à trous la mêle à
//! celle des voisins semblables, d'autant plus que son erreur estimée est grande.
//! Scène et caméra immobiles, l'image tend vers la photo, aux éclats plafonnés près.

use std::collections::BTreeMap;
use std::error::Error;
use std::sync::Arc;
use std::time::Instant;

use engine_core::{DQuat, DVec3};
use glam::Mat4;

use crate::camera::Camera;
use crate::mesh::Vertex;
use crate::pace::Pace;
use crate::photo::{Lens, Light, optics};
use crate::render::DEPTH;
use crate::scene::Drawn;
use crate::tracer::{Row, body, lighting, row, solids, turn, words};

/// Images gardées en mémoire au plus : rien ne bouge, la caméra bouge, un corps bouge.
/// Plus il y en a, moins il y a de grain, mais plus une ombre qui bouge traîne.
const STILL: f32 = 4096.0;
const TURNING: f32 = 64.0;
const MOVING: f32 = 16.0;
/// Déplacement (m) et rotation sous lesquels un corps est tenu pour immobile entre
/// deux images.
const MOTION: f64 = 1e-5;
/// Plafond d'un parcours, une surface blanche au soleil valant environ 1 : un éclat
/// rare resterait à l'écran sous forme de tache.
const BRIGHTEST: f32 = 8.0;
/// Écart entre voisins à chaque tour du filtre.
const SPACINGS: [u32; 5] = [1, 2, 4, 8, 16];
const GROUP: u32 = 8;
/// Octets par pixel des tampons de `live.wgsl`.
const PIXEL: u64 = 48;
const GUIDE: u64 = 16;
const LIGHT: u64 = 16;

/// Tampons d'une taille d'image.
struct Canvas {
    size: (u32, u32),
    /// Mémoire de l'image précédente et de celle-ci, à tour de rôle.
    pixels: [wgpu::Buffer; 2],
    guides: wgpu::Buffer,
    lights: [wgpu::Buffer; 2],
}

/// Tampon de scène, agrandi au besoin.
struct Store(wgpu::Buffer);

impl Store {
    fn new(device: &wgpu::Device, bytes: u64) -> Self {
        Self(storage(device, bytes))
    }

    fn fill<T: bytemuck::NoUninit>(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        data: &[T],
    ) {
        let data: &[u8] = bytemuck::cast_slice(data);
        if data.len() as u64 > self.0.size() {
            self.0 = storage(device, (data.len() as u64).next_power_of_two());
        }
        queue.write_buffer(&self.0, 0, data);
    }
}

fn storage(device: &wgpu::Device, size: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("lumière"),
        size,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn uniform(device: &wgpu::Device, rows: usize) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("lumière"),
        size: (rows * size_of::<Row>()) as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn bind(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    entries: &[(u32, &wgpu::Buffer)],
) -> wgpu::BindGroup {
    let entries: Vec<_> = entries
        .iter()
        .map(|&(binding, buffer)| wgpu::BindGroupEntry {
            binding,
            resource: buffer.as_entire_binding(),
        })
        .collect();
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("lumière"),
        layout,
        entries: &entries,
    })
}

/// Ce que l'image précédente montrait.
struct Before {
    lens: Lens,
    bodies: Vec<Drawn>,
    /// Numéro, dans la scène optique, de chaque corps affiché.
    numbers: Vec<Option<usize>>,
}

/// Le même corps, à peu près au même endroit.
fn same(a: &Drawn, b: &Drawn) -> bool {
    a.visual.mesh == b.visual.mesh
        && a.visual.scale == b.visual.scale
        && a.visual.color == b.visual.color
        && a.position.distance_squared(b.position) < 0.25
}

fn moved(a: &Drawn, b: &Drawn) -> bool {
    let turned = |q: DQuat| [q.x, q.y, q.z, q.w];
    let gap = turned(a.orientation)
        .into_iter()
        .zip(turned(b.orientation))
        .any(|(x, y)| (x - y).abs() > MOTION);
    gap || a.position.distance_squared(b.position) > MOTION * MOTION
}

/// Pour chaque corps, sa place dans la liste précédente. Les deux listes sont dans le
/// même ordre, à quelques ajouts et retraits près.
fn matches(bodies: &[Drawn], before: &[Drawn]) -> Vec<Option<usize>> {
    let mut start = 0;
    bodies
        .iter()
        .map(|body| {
            let found = start + before[start..].iter().position(|old| same(body, old))?;
            start = found + 1;
            Some(found)
        })
        .collect()
}

pub struct Live {
    trace: wgpu::ComputePipeline,
    variance: wgpu::ComputePipeline,
    smooth: wgpu::ComputePipeline,
    show: wgpu::RenderPipeline,
    params: wgpu::Buffer,
    live: wgpu::Buffer,
    shown: wgpu::Buffer,
    spacings: Vec<wgpu::Buffer>,
    pieces: Store,
    surfaces: Store,
    numbers: Store,
    motions: Store,
    canvas: Option<Canvas>,
    picture: Option<wgpu::BindGroup>,
    before: Option<Before>,
    frame: u32,
    pace: Pace,
}

impl Live {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let source = concat!(include_str!("tracer.wgsl"), include_str!("live.wgsl"));
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lumière"),
            source: wgpu::ShaderSource::Wgsl(source.into()),
        });
        let compute = |entry| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: None,
                module: &shader,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("montrer"),
            source: wgpu::ShaderSource::Wgsl(include_str!("show.wgsl").into()),
        });
        let show = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("montrer"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vertex"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fragment"),
                compilation_options: Default::default(),
                targets: &[Some(format.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        Self {
            trace: compute("trace"),
            variance: compute("variance"),
            smooth: compute("smooth_light"),
            show,
            params: uniform(device, 9),
            live: uniform(device, 5),
            shown: uniform(device, 9),
            spacings: SPACINGS.iter().map(|_| uniform(device, 1)).collect(),
            pieces: Store::new(device, 4096),
            surfaces: Store::new(device, 4096),
            numbers: Store::new(device, 4096),
            motions: Store::new(device, 4096),
            canvas: None,
            picture: None,
            before: None,
            frame: 0,
            pace: Pace::live(),
        }
    }

    /// Toujours calculer à la taille de la fenêtre.
    #[cfg(test)]
    fn at_full_size(mut self) -> Self {
        self.pace = Pace::fixed();
        self
    }

    /// Texte à l'écran.
    pub fn line(&self) -> String {
        let percent = 100.0 * self.pace.part();
        format!(
            "LUMIERE EN DIRECT   {:.0} MS   TAILLE {percent:.0} %   L: ARRETER",
            self.pace.average()
        )
    }

    fn canvas(&mut self, device: &wgpu::Device, window: (u32, u32)) -> Result<(), Box<dyn Error>> {
        let size = self.pace.size(window);
        if self.canvas.as_ref().is_some_and(|c| c.size == size) {
            return Ok(());
        }
        let count = u64::from(size.0) * u64::from(size.1);
        let limits = device.limits();
        let most = limits.max_buffer_size;
        let most = most.min(limits.max_storage_buffer_binding_size);
        if count * PIXEL > most {
            return Err("image trop grande pour la carte graphique".into());
        }
        let make = |bytes| storage(device, count * bytes);
        self.canvas = Some(Canvas {
            size,
            pixels: [make(PIXEL), make(PIXEL)],
            guides: make(GUIDE),
            lights: [make(LIGHT), make(LIGHT)],
        });
        self.before = None;
        Ok(())
    }

    /// Ajoute à `encoder` le calcul d'une image de `window` pixels.
    #[allow(clippy::too_many_arguments)]
    pub fn compute(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        bodies: &[Drawn],
        fragments: &BTreeMap<u64, Arc<[Vertex]>>,
        camera: &Camera,
        window: (u32, u32),
    ) -> Result<(), Box<dyn Error>> {
        self.canvas(device, window)?;
        let Some(canvas) = &self.canvas else {
            return Ok(());
        };
        let (width, height) = canvas.size;
        let lens = Lens::new(camera, window);
        let (scene, placed) = optics(bodies, fragments)?;
        let solids = solids(&scene)?;
        let surfaces: Vec<[Row; 5]> = scene
            .surfaces()
            .enumerate()
            .map(|(i, (surface, orientation))| body(surface, orientation, scene.air_film(i)))
            .collect();

        // Ce qui a bougé depuis l'image précédente. Corps 0 : le sol.
        let mut numbers = vec![None; bodies.len()];
        for (number, &index) in placed.iter().enumerate() {
            numbers[index] = Some(number + 1);
        }
        let still = [
            row(DVec3::ZERO, 0.0),
            turn(DQuat::IDENTITY),
            row(DVec3::ZERO, 0.0),
            turn(DQuat::IDENTITY),
        ];
        let mut motions = vec![still];
        let mut memory = 0.0;
        if let Some(before) = &self.before {
            let found = matches(bodies, &before.bodies);
            let mut changed = bodies.len() != before.bodies.len();
            for &index in &placed {
                let new = &bodies[index];
                let old = found[index].map(|i| (&before.bodies[i], before.numbers[i]));
                changed |= old.is_none_or(|(old, _)| moved(new, old));
                // Un corps nouveau n'a pas de passé : numéro impossible.
                let (old, number) = match old {
                    Some((old, Some(number))) => (old, number as f64),
                    _ => (new, 65_534.0),
                };
                motions.push([
                    row(new.position, 0.0),
                    turn(new.orientation),
                    row(old.position, number),
                    turn(old.orientation),
                ]);
            }
            memory = if changed {
                MOVING
            } else if before.lens == lens {
                STILL
            } else {
                TURNING
            };
        } else {
            motions.resize(placed.len() + 1, still);
        }

        self.pieces.fill(device, queue, &solids.pieces);
        self.surfaces.fill(device, queue, &surfaces);
        self.numbers.fill(device, queue, &solids.numbers);
        self.motions.fill(device, queue, &motions);
        let mut params = [[0.0; 4]; 9];
        params[..7].copy_from_slice(&lighting(&lens, &Light::new()));
        params[7] = words([width, height, self.frame, 1]);
        let [endless, tree, boxes] = solids.zones;
        params[8] = words([0, endless, tree, boxes]);
        queue.write_buffer(&self.params, 0, bytemuck::cast_slice(&params));
        let old = self.before.as_ref().map_or(lens, |before| before.lens);
        let pixel = 2.0 * lens.up.length() / f64::from(height);
        // Bords lissés par décalage à l'arrêt seulement : en mouvement ils scintillent.
        let shift = if memory == STILL { 1.0 } else { 0.0 };
        let live = [
            row(old.eye, 0.0),
            row(old.forward, 0.0),
            row(old.right, 0.0),
            row(old.up, 0.0),
            [memory, shift, BRIGHTEST, pixel as f32],
        ];
        queue.write_buffer(&self.live, 0, bytemuck::cast_slice(&live));
        let projection: Mat4 = camera.view_projection(window.0 as f32 / window.1.max(1) as f32);
        let mut shown = [[0.0; 4]; 9];
        shown[..4].copy_from_slice(&projection.to_cols_array_2d());
        shown[4..8].copy_from_slice(&params[..4]);
        shown[8] = [width, height, window.0, window.1].map(|v| v as f32);
        queue.write_buffer(&self.shown, 0, bytemuck::cast_slice(&shown));

        let now = (self.frame % 2) as usize;
        let (pixels, past) = (&canvas.pixels[now], &canvas.pixels[1 - now]);
        let [first, second] = &canvas.lights;
        let run = |encoder: &mut wgpu::CommandEncoder,
                   pipeline: &wgpu::ComputePipeline,
                   scene: &[(u32, &wgpu::Buffer)],
                   image: &[(u32, &wgpu::Buffer)]| {
            let groups = [scene, image].map(|entries| entries.to_vec());
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            for (index, entries) in (0..).zip(&groups) {
                let layout = pipeline.get_bind_group_layout(index);
                pass.set_bind_group(index, &bind(device, &layout, entries), &[]);
            }
            pass.dispatch_workgroups(width.div_ceil(GROUP), height.div_ceil(GROUP), 1);
        };
        let scene = [
            (0, &self.params),
            (1, &self.pieces.0),
            (2, &self.surfaces.0),
            (3, &self.numbers.0),
        ];
        let image = [
            (0, &self.live),
            (1, &self.motions.0),
            (2, past),
            (3, pixels),
            (4, &canvas.guides),
        ];
        run(encoder, &self.trace, &scene, &image);
        let guides = (4, &canvas.guides);
        let image = [(0, &self.live), (3, pixels), guides, (6, first)];
        run(encoder, &self.variance, &scene[..1], &image);
        let (mut from, mut to) = (first, second);
        for (spacing, step) in self.spacings.iter().zip(SPACINGS) {
            queue.write_buffer(spacing, 0, bytemuck::cast_slice(&[words([step, 0, 0, 0])]));
            let image = [(0, &self.live), guides, (5, from), (6, to), (7, spacing)];
            run(encoder, &self.smooth, &scene[..1], &image);
            (from, to) = (to, from);
        }
        let layout = self.show.get_bind_group_layout(0);
        let entries = [
            (0, &self.shown),
            (1, pixels),
            (2, &canvas.guides),
            (3, from),
        ];
        self.picture = Some(bind(device, &layout, &entries));
        self.before = Some(Before {
            lens,
            bodies: bodies.to_vec(),
            numbers,
        });
        self.frame = self.frame.wrapping_add(1);
        Ok(())
    }

    /// Envoie le calcul et attend sa fin, pour en mesurer la durée : sans attendre, la
    /// synchronisation avec l'écran s'y ajouterait. La physique a son propre fil.
    pub fn send(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        work: wgpu::CommandEncoder,
    ) -> Result<(), Box<dyn Error>> {
        let start = Instant::now();
        queue.submit([work.finish()]);
        device.poll(wgpu::PollType::wait_indefinitely())?;
        self.pace.adapt(start.elapsed().as_secs_f64() * 1e3);
        Ok(())
    }

    /// Montre la dernière image calculée, avec sa profondeur.
    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        if let Some(picture) = &self.picture {
            pass.set_pipeline(&self.show);
            pass.set_bind_group(0, picture, &[]);
            pass.draw(0..3, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::Mesh;
    use crate::photo::{Engine, Photo};
    use crate::render::{Frame, Renderer};
    use crate::scene::{Kind, Scene, compute};
    use crate::screenshot::{FORMAT, SIZE, capture, write_png};

    #[test]
    fn a_removed_or_added_body_does_not_mix_up_the_others() {
        let bodies: Vec<Drawn> = Scene::new(Kind::Wall)
            .unwrap()
            .view()
            .drawn(false)
            .collect();
        let all: Vec<_> = (0..bodies.len()).map(Some).collect();
        assert_eq!(matches(&bodies, &bodies), all);
        let mut fewer = bodies.clone();
        fewer.remove(1);
        let mut expected = all.clone();
        expected.remove(1);
        assert_eq!(matches(&fewer, &bodies), expected);
        // Le corps ajouté n'a pas de passé.
        assert_eq!(matches(&bodies, &fewer)[1], None);
        assert_eq!(matches(&bodies, &fewer)[2], Some(1));
        let mut shifted = bodies[0];
        assert!(!moved(&shifted, &bodies[0]));
        shifted.position.x += 1e-3;
        assert!(moved(&shifted, &bodies[0]) && same(&shifted, &bodies[0]));
    }

    /// Carte graphique et lumière en direct, sans fenêtre.
    struct Studio {
        device: wgpu::Device,
        queue: wgpu::Queue,
        live: Live,
        renderer: Renderer,
    }

    impl Studio {
        fn new() -> Self {
            let instance =
                wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
            let options = wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            };
            let adapter = pollster::block_on(instance.request_adapter(&options)).unwrap();
            let (device, queue) =
                pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                    required_limits: adapter.limits(),
                    ..Default::default()
                }))
                .unwrap();
            Self {
                live: Live::new(&device, FORMAT).at_full_size(),
                renderer: Renderer::new(&device, &queue, FORMAT, SIZE.0, SIZE.1),
                device,
                queue,
            }
        }

        fn frame(&mut self, bodies: &[Drawn], fragments: &Fragments, camera: &Camera) {
            let mut encoder = self.device.create_command_encoder(&Default::default());
            self.live
                .compute(
                    &self.device,
                    &self.queue,
                    &mut encoder,
                    bodies,
                    fragments,
                    camera,
                    SIZE,
                )
                .unwrap();
            self.live.send(&self.device, &self.queue, encoder).unwrap();
        }

        fn picture(&mut self, camera: &Camera, ghost: Option<Drawn>) -> Vec<u8> {
            let frame = Frame {
                view_projection: camera.view_projection(SIZE.0 as f32 / SIZE.1 as f32),
                eye: camera.eye,
                bodies: &[],
                ghosts: ghost.as_slice(),
                quads: &[],
                photo: false,
                live: Some(&self.live),
                size: SIZE,
            };
            capture(&self.device, &self.queue, |encoder, view| {
                self.renderer
                    .draw(&self.device, &self.queue, encoder, view, &frame);
            })
            .unwrap()
        }
    }

    type Fragments = BTreeMap<u64, Arc<[Vertex]>>;

    /// Écart quadratique moyen entre deux images, en niveaux sur 255.
    fn gap(a: &[u8], b: &[u8]) -> f64 {
        let square: f64 = a
            .iter()
            .zip(b)
            .map(|(a, b)| f64::from(a.abs_diff(*b)).powi(2))
            .sum();
        (square / (a.len() as f64 * 0.75)).sqrt()
    }

    fn write(name: &str, pixels: &[u8]) {
        if let Some(folder) = std::env::var_os("DIRECT") {
            let path = std::path::Path::new(&folder).join(format!("{name}.png"));
            write_png(std::fs::File::create(path).unwrap(), pixels, SIZE).unwrap();
        }
    }

    fn photograph(bodies: &[Drawn], fragments: &Fragments, camera: &Camera, n: u32) -> Vec<u8> {
        let photo = Photo::new(bodies, fragments, camera, SIZE, Engine::Card, compute()).unwrap();
        photo.wait(n);
        photo.image().0
    }

    #[test]
    #[ignore]
    fn tmp_glass() {
        let glass = physics_structures::Material::named("VERRE").unwrap();
        let bodies = vec![Drawn {
            position: DVec3::new(0.0, 0.0, 0.5),
            orientation: DQuat::IDENTITY,
            visual: crate::scene::Visual {
                mesh: Mesh::Cube,
                scale: DVec3::splat(0.5),
                color: glass.color,
                opacity: glass.opacity(),
                material: Some(glass),
            },
        }];
        let camera = Camera::facing(DVec3::new(0.3, -1.3, 2.0), DVec3::new(0.0, 0.0, 0.5));
        let mut studio = Studio::new();
        for _ in 0..150 {
            studio.frame(&bodies, &BTreeMap::new(), &camera);
        }
        write("verre-direct", &studio.picture(&camera, None));
        write(
            "verre-photo",
            &photograph(&bodies, &BTreeMap::new(), &camera, 3000),
        );
    }

    /// L'aperçu d'une pose passe derrière ce qui le cache, et devant le reste.
    #[test]
    #[ignore = "demande une carte graphique"]
    fn the_preview_of_a_piece_hides_behind_the_scene() {
        let view = Scene::new(Kind::Shapes).unwrap().view();
        let bodies: Vec<Drawn> = view.drawn(false).collect();
        let camera = Camera::new();
        let mut studio = Studio::new();
        studio.frame(&bodies, view.fragments(), &camera);
        let alone = studio.picture(&camera, None);
        // Un petit cube sur la ligne qui va de l'œil au centre d'un corps.
        let cube = bodies.iter().find(|b| b.visual.mesh == Mesh::Cube).unwrap();
        let at = |part: f64| {
            let mut ghost = *cube;
            ghost.visual.scale = DVec3::splat(0.02);
            ghost.position = camera.eye.lerp(cube.position, part);
            Some(ghost)
        };
        assert!(studio.picture(&camera, at(0.7)) != alone);
        assert!(studio.picture(&camera, at(1.0)) == alone);
    }

    /// Coût selon le nombre de corps, en 960 × 540.
    #[test]
    #[ignore = "mesure : demande une carte graphique et --release"]
    fn live_light_cost() {
        let shapes: Vec<Drawn> = Scene::new(Kind::Shapes)
            .unwrap()
            .view()
            .drawn(false)
            .collect();
        for copies in [1, 16, 170] {
            let bodies: Vec<Drawn> = (0..copies)
                .flat_map(|copy| {
                    shapes.iter().map(move |body| {
                        let mut body = *body;
                        body.position.y += 1.5 * f64::from(copy % 20);
                        body.position.z += 1.5 * f64::from(copy / 20);
                        body
                    })
                })
                .collect();
            let mut studio = Studio::new();
            let mut camera = Camera::new();
            let start = Instant::now();
            for _ in 0..60 {
                camera.look(1.0, 0.0);
                studio.frame(&bodies, &BTreeMap::new(), &camera);
            }
            let time = start.elapsed().as_secs_f64() / 0.06;
            // Sans la carte : ranger la scène à chaque image.
            let start = Instant::now();
            for _ in 0..10 {
                let (scene, _) = optics(&bodies, &BTreeMap::new()).unwrap();
                solids(&scene).unwrap();
            }
            let sorting = start.elapsed().as_secs_f64() / 0.01;
            println!(
                "{} corps : {time:.1} ms par image, dont {sorting:.1} pour ranger la scène",
                bodies.len()
            );
        }
    }

    #[test]
    #[ignore = "demande une carte graphique ; écrit des images dans le dossier DIRECT"]
    fn a_reduced_image_shows_the_same_scene() {
        let view = Scene::new(Kind::Shapes).unwrap().view();
        let bodies: Vec<Drawn> = view.drawn(false).collect();
        let camera = Camera::new();
        let mut studio = Studio::new();
        studio
            .renderer
            .sync(&studio.device, &studio.queue, view.fragments());
        let [whole, half] = [None, Some((SIZE.0 / 2, SIZE.1 / 2))].map(|small| {
            studio.renderer.shrink(&studio.device, small);
            let frame = Frame {
                view_projection: camera.view_projection(SIZE.0 as f32 / SIZE.1 as f32),
                eye: camera.eye,
                bodies: &bodies,
                ghosts: &[],
                quads: &[],
                photo: false,
                live: None,
                size: SIZE,
            };
            let (device, queue) = (&studio.device, &studio.queue);
            capture(device, queue, |encoder, target| {
                studio.renderer.draw(device, queue, encoder, target, &frame);
            })
            .unwrap()
        });
        write("reduite", &half);
        // Seuls les bords sont plus flous.
        let gap = gap(&whole, &half);
        println!("écart : {gap:.1} niveaux");
        assert!(gap > 0.0 && gap < 12.0);
    }

    /// Coût de l'affichage ordinaire selon la taille de l'image et le nombre de corps.
    #[test]
    #[ignore = "mesure : demande une carte graphique et --release"]
    fn ordinary_display_cost() {
        let body = Scene::new(Kind::Wall)
            .unwrap()
            .view()
            .drawn(false)
            .next()
            .unwrap();
        for count in [10, 2000] {
            let bodies: Vec<Drawn> = (0..count)
                .map(|i| {
                    let mut body = body;
                    let at = [i % 20, i / 20 % 10, i / 200].map(f64::from);
                    body.position = DVec3::from_array(at) * 0.5;
                    body
                })
                .collect();
            let mut studio = Studio::new();
            let camera = Camera::new();
            for part in [1.0, 0.5] {
                let small = (part < 1.0).then_some((SIZE.0 / 2, SIZE.1 / 2));
                studio.renderer.shrink(&studio.device, small);
                let frame = Frame {
                    view_projection: camera.view_projection(16.0 / 9.0),
                    eye: camera.eye,
                    bodies: &bodies,
                    ghosts: &[],
                    quads: &[],
                    photo: false,
                    live: None,
                    size: SIZE,
                };
                let texture = studio.device.create_texture(&wgpu::TextureDescriptor {
                    label: None,
                    size: wgpu::Extent3d {
                        width: SIZE.0,
                        height: SIZE.1,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: FORMAT,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                    view_formats: &[],
                });
                let view = texture.create_view(&Default::default());
                let mut time = 0.0;
                for round in 0..60 {
                    let start = Instant::now();
                    let mut encoder = studio.device.create_command_encoder(&Default::default());
                    let (device, queue) = (&studio.device, &studio.queue);
                    studio
                        .renderer
                        .draw(device, queue, &mut encoder, &view, &frame);
                    queue.submit([encoder.finish()]);
                    device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
                    if round >= 10 {
                        time += start.elapsed().as_secs_f64() * 1e3 / 50.0;
                    }
                }
                println!("{count} corps, taille {part} : {time:.2} ms par image");
            }
        }
    }

    /// Tolérances, en niveaux sur 255 : en mouvement, au moins trois fois moins d'écart
    /// à la photo qu'une seule passe brute ; à l'arrêt, 2 niveaux, ou 6 avec des verres :
    /// leurs taches de lumière, plafonnées, arrivent lentement.
    #[test]
    #[ignore = "demande une carte graphique ; écrit des images dans le dossier DIRECT"]
    fn live_light_looks_like_the_photo() {
        let view = Scene::new(Kind::Shapes).unwrap().view();
        let scenes: [(&str, Vec<Drawn>, Fragments); 2] = [
            (
                "formes",
                view.drawn(false).collect(),
                view.fragments().clone(),
            ),
            ("matieres", crate::photo::tests::gallery(), BTreeMap::new()),
        ];
        for (name, mut bodies, fragments) in scenes {
            // Référence : assez de passes pour que son propre bruit compte peu.
            let mut studio = Studio::new();
            let mut camera = Camera::new();
            studio.frame(&bodies, &fragments, &camera);
            let raw = {
                let photo = Photo::new(
                    &bodies,
                    &fragments,
                    &camera,
                    SIZE,
                    Engine::Processor,
                    compute(),
                );
                let photo = photo.unwrap();
                photo.wait(1);
                photo.image().0
            };
            let exact = photograph(&bodies, &fragments, &camera, 1500);
            let first = studio.picture(&camera, None);
            // La caméra avance et tourne, puis un corps glisse.
            for _ in 0..30 {
                camera.look(3.0, 0.5);
                camera.walk(0.02, 0.02, 0.0);
                studio.frame(&bodies, &fragments, &camera);
            }
            let turned = studio.picture(&camera, None);
            let turned_exact = photograph(&bodies, &fragments, &camera, 1500);
            for _ in 0..30 {
                bodies[0].position.x += 0.02;
                studio.frame(&bodies, &fragments, &camera);
            }
            let slid = studio.picture(&camera, None);
            let slid_exact = photograph(&bodies, &fragments, &camera, 1500);
            let start = Instant::now();
            for _ in 0..400 {
                studio.frame(&bodies, &fragments, &camera);
            }
            let time = start.elapsed().as_secs_f64() / 0.4;
            let rest = studio.picture(&camera, None);
            write(&format!("{name}-brute"), &raw);
            write(&format!("{name}-premiere"), &first);
            write(&format!("{name}-camera"), &turned);
            write(&format!("{name}-corps"), &slid);
            write(&format!("{name}-arret"), &rest);
            write(&format!("{name}-photo"), &slid_exact);
            let gaps = [
                gap(&raw, &exact),
                gap(&first, &exact),
                gap(&turned, &turned_exact),
                gap(&slid, &slid_exact),
                gap(&rest, &slid_exact),
            ];
            println!("{name} : brute, première, caméra, corps, arrêt {gaps:.2?} ; {time:.1} ms");
            assert!(gaps[2] < gaps[0] / 3.0 && gaps[3] < gaps[0] / 3.0);
            assert!(gaps[4] < if name == "formes" { 2.0 } else { 6.0 });
        }
    }
}
