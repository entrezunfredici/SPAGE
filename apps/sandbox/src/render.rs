//! Rendu minimal : maillages instanciés, une lumière, un tampon de profondeur.
//! Il ne fait que lire la scène ; la simulation ignore son existence.

use std::collections::BTreeMap;
use std::sync::Arc;

use engine_core::DVec3;
use glam::{Mat4, Quat, Vec3};

use crate::backdrop::Backdrop;
use crate::build::{MAX_SIDES, MIN_SIDES, Mesh};
use crate::enlarge::Enlarge;
use crate::hud::Quad;
use crate::live::Live;
use crate::mesh::{self, Vertex};
use crate::outline::Outline;
use crate::scene::Drawn;
use crate::shadow::{self, Light};
use crate::sun;

pub const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Places réservées au départ pour les instances ; la mémoire grandit ensuite
/// avec le nombre de corps.
const FIRST_INSTANCES: u64 = 256;
/// Rectangles du texte à l'écran.
const MAX_QUADS: u64 = 12_000;
const SKY: wgpu::Color = wgpu::Color {
    r: 0.45,
    g: 0.62,
    b: 0.82,
    a: 1.0,
};

/// Taille des réglages communs : projection, soleil, puis vue du soleil.
const GLOBALS: u64 = 144;

fn globals(projection: Mat4, light: Light) -> [f32; 36] {
    let mut data = [0.0; 36];
    data[..16].copy_from_slice(&projection.to_cols_array());
    data[16..19].copy_from_slice(&sun::direction().as_vec3().to_array());
    data[19] = light.texel;
    data[20..].copy_from_slice(&light.projection.to_cols_array());
    data
}

/// Colonnes de la transformation, puis couleur.
type Instance = [[f32; 4]; 5];

fn instance(model: Mat4, color: [f32; 3], flag: f32) -> Instance {
    let [a, b, c, d] = model.to_cols_array_2d();
    [a, b, c, d, [color[0], color[1], color[2], flag]]
}

/// Transformation d'un corps, convertie en `f32` pour le GPU.
fn model(body: &Drawn) -> Mat4 {
    let q = body.orientation;
    let rotation = Quat::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32).normalize();
    Mat4::from_scale_rotation_translation(
        body.visual.scale.as_vec3(),
        rotation,
        body.position.as_vec3(),
    )
}

struct Geometry {
    buffer: wgpu::Buffer,
    count: u32,
    /// Plus grande coordonnée sur chaque axe.
    reach: Vec3,
}

impl Geometry {
    fn new(device: &wgpu::Device, queue: &wgpu::Queue, vertices: &[Vertex]) -> Self {
        let data = bytemuck::cast_slice(vertices);
        Self {
            buffer: buffer(device, queue, data, wgpu::BufferUsages::VERTEX),
            count: vertices.len() as u32,
            reach: vertices.iter().fold(Vec3::ZERO, |most, vertex| {
                most.max(Vec3::new(vertex[0], vertex[1], vertex[2]).abs())
            }),
        }
    }

    /// Boule qui contient ce corps.
    fn ball(&self, body: &Drawn) -> (Vec3, f32) {
        let half = self.reach * body.visual.scale.as_vec3();
        (body.position.as_vec3(), half.length())
    }
}

/// Valeurs de `color.a` comprises par l'ombrage.
const LIT: f32 = 0.0;
/// Morceau d'un objet : sans la bande sombre, qui montrerait la découpe.
const PIECE: f32 = 0.25;
const CHECKER: f32 = 1.0;
const FLAT: f32 = 2.0;
const GHOST: f32 = 3.0;

fn opaque(body: &Drawn) -> bool {
    body.visual.opacity >= 1.0 && body.visual.mesh != Mesh::Puff
}

/// Maillages connus, dans l'ordre des tampons ; le sol vient après.
fn kinds() -> Vec<Mesh> {
    let mut kinds = vec![Mesh::Cube, Mesh::Sphere, Mesh::Cylinder, Mesh::Puff];
    kinds.extend((MIN_SIDES..=MAX_SIDES).map(Mesh::Prism));
    kinds.extend((MIN_SIDES..=MAX_SIDES).map(Mesh::Pyramid));
    kinds
}

type Fragments = BTreeMap<u64, (Arc<[Vertex]>, Geometry)>;

/// Maillage de ce corps, s'il est connu.
fn find<'a>(
    meshes: &'a [Geometry],
    fragments: &'a Fragments,
    kinds: &[Mesh],
    body: &Drawn,
) -> Option<&'a Geometry> {
    match body.visual.mesh {
        Mesh::Fragment(number) => fragments.get(&number).map(|(_, geometry)| geometry),
        mesh => meshes.get(kinds.iter().position(|&kind| kind == mesh)?),
    }
}

/// Tout ce qu'une image montre.
pub struct Frame<'a> {
    pub view_projection: Mat4,
    /// Position de la caméra, autour de laquelle le ciel est placé.
    pub eye: DVec3,
    pub bodies: &'a [Drawn],
    /// Aperçu de ce qui va être posé.
    pub ghosts: &'a [Drawn],
    pub quads: &'a [Quad],
    /// Montrer l'image de [`Renderer::set_photo`] à la place de la scène.
    pub photo: bool,
    /// La lumière en direct tient lieu de sol, de ciel et de scène ; `bodies` ne
    /// contient alors que ce qui s'y ajoute.
    pub live: Option<&'a Live>,
    pub size: (u32, u32),
}

pub struct Renderer {
    pipeline: wgpu::RenderPipeline,
    /// Corps transparents : mélange, sans écrire la profondeur.
    clear: wgpu::RenderPipeline,
    /// La scène vue du soleil, son image et ses réglages.
    cast: wgpu::RenderPipeline,
    cast_bind: wgpu::BindGroup,
    shadows: wgpu::TextureView,
    globals: wgpu::Buffer,
    bind: wgpu::BindGroup,
    /// Les formes de [`kinds`], puis le sol.
    meshes: Vec<Geometry>,
    /// Morceaux de pièces cassées, créés à la demande.
    /// Maillage affiché et sa géométrie : un maillage qui change (même numéro,
    /// autre `Arc`) est renvoyé à la carte.
    fragments: Fragments,
    /// Dernier contour sur mesure montré en aperçu.
    custom: Vec<(Outline, Geometry)>,
    instances: wgpu::Buffer,
    /// Projection et instances du texte à l'écran.
    screen: wgpu::Buffer,
    screen_bind: wgpu::BindGroup,
    text: wgpu::Buffer,
    depth: wgpu::TextureView,
    backdrop: Backdrop,
    enlarge: Enlarge,
}

pub fn depth_view(device: &wgpu::Device, width: u32, height: u32) -> wgpu::TextureView {
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("profondeur"),
            size: wgpu::Extent3d {
                width: width.max(1),
                height: height.max(1),
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        })
        .create_view(&wgpu::TextureViewDescriptor::default())
}

fn buffer(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    data: &[u8],
    usage: wgpu::BufferUsages,
) -> wgpu::Buffer {
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: data.len() as u64,
        usage: usage | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&buffer, 0, data);
    buffer
}

/// Tampon pour `count` instances.
fn instance_buffer(device: &wgpu::Device, count: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("instances"),
        size: count * size_of::<Instance>() as u64,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

impl Renderer {
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        format: wgpu::TextureFormat,
        width: u32,
        height: u32,
    ) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scène"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let uniform = wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: None,
            entries: &[
                uniform,
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
            ],
        });
        // L'image des ombres ne peut pas se lire pendant qu'elle se dessine.
        let cast_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: None,
            entries: &[uniform],
        });
        let (shadows, sampler) = shadow::map(device);
        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("caméra"),
            size: GLOBALS,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group = |globals: &wgpu::Buffer| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: globals.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&shadows),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&sampler),
                    },
                ],
            })
        };
        let bind = bind_group(&globals);
        let cast_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &cast_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: globals.as_entire_binding(),
            }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });

        let vertex_attributes = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];
        let instance_attributes = wgpu::vertex_attr_array![
            2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4, 6 => Float32x4
        ];
        let plain = [Some(format.into())];
        let blended = [Some(wgpu::ColorTargetState {
            blend: Some(wgpu::BlendState::ALPHA_BLENDING),
            ..format.into()
        })];
        let buffers = [
            Some(wgpu::VertexBufferLayout {
                array_stride: size_of::<Vertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &vertex_attributes,
            }),
            Some(wgpu::VertexBufferLayout {
                array_stride: size_of::<Instance>() as u64,
                step_mode: wgpu::VertexStepMode::Instance,
                attributes: &instance_attributes,
            }),
        ];
        let build = |transparent: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("scène"),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vertex"),
                    compilation_options: Default::default(),
                    buffers: &buffers,
                },
                primitive: wgpu::PrimitiveState {
                    cull_mode: Some(wgpu::Face::Back),
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: Some(!transparent),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fragment"),
                    compilation_options: Default::default(),
                    targets: if transparent { &blended } else { &plain },
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let pipeline = build(false);
        let clear = build(true);
        let cast_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&cast_layout)],
            immediate_size: 0,
        });
        let cast = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("ombres"),
            layout: Some(&cast_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("shade_caster"),
                compilation_options: Default::default(),
                buffers: &buffers,
            },
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            fragment: None,
            multiview_mask: None,
            cache: None,
        });

        let screen = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("écran"),
            size: GLOBALS,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let screen_bind = bind_group(&screen);
        let text = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("texte"),
            size: MAX_QUADS * size_of::<Instance>() as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let meshes = kinds()
            .into_iter()
            .map(|kind| match kind {
                Mesh::Cube => mesh::cube(),
                Mesh::Sphere | Mesh::Puff => mesh::sphere(),
                Mesh::Cylinder => mesh::cylinder(),
                Mesh::Prism(sides) => mesh::prism(sides),
                Mesh::Pyramid(sides) => mesh::pyramid(sides),
                // Jamais parmi les formes standard : voir `sync`.
                Mesh::Fragment(_) | Mesh::Custom(_) => Vec::new(),
            })
            .chain([mesh::ground()])
            .map(|vertices| Geometry::new(device, queue, &vertices))
            .collect();
        let instances = instance_buffer(device, FIRST_INSTANCES);
        Self {
            pipeline,
            clear,
            cast,
            cast_bind,
            shadows,
            globals,
            bind,
            meshes,
            fragments: BTreeMap::new(),
            custom: Vec::new(),
            instances,
            screen,
            screen_bind,
            text,
            depth: depth_view(device, width, height),
            backdrop: Backdrop::new(device, format),
            enlarge: Enlarge::new(device, format),
        }
    }

    /// Image RVBA (sRVB) à montrer quand [`Frame::photo`] est vrai.
    pub fn set_photo(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        pixels: &[u8],
        size: (u32, u32),
    ) {
        self.backdrop.set(device, queue, pixels, size);
    }

    /// Crée les maillages des nouveaux morceaux et oublie les disparus.
    pub fn sync(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        fragments: &BTreeMap<u64, Arc<[Vertex]>>,
    ) {
        self.fragments
            .retain(|number, _| fragments.contains_key(number));
        for (&number, shared) in fragments {
            let vertices: &[Vertex] = shared;
            let current = self
                .fragments
                .get(&number)
                .is_some_and(|(known, _)| Arc::ptr_eq(known, shared));
            if !vertices.is_empty() && !current {
                let geometry = Geometry::new(device, queue, vertices);
                self.fragments.insert(number, (shared.clone(), geometry));
            }
        }
    }

    pub fn resize(&mut self, device: &wgpu::Device, width: u32, height: u32) {
        self.depth = depth_view(device, width, height);
    }

    /// Dessine les prochaines scènes dans une image de cette taille, ensuite agrandie ;
    /// `None` : à la taille de la fenêtre. Ni la photo ni la lumière en direct, qui a sa
    /// propre taille, n'en dépendent.
    pub fn shrink(&mut self, device: &wgpu::Device, size: Option<(u32, u32)>) {
        self.enlarge.set(device, size);
    }

    /// Dessine le sol, les corps, l'aperçu, puis le texte par-dessus.
    pub fn draw(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target: &wgpu::TextureView,
        frame: &Frame<'_>,
    ) {
        let kinds = kinds();
        // La lumière en direct calcule ses propres ombres.
        let light = if frame.live.is_some() || frame.photo {
            Light::NONE
        } else {
            let solid = frame.bodies.iter().filter(|body| opaque(body));
            let balls = solid.filter_map(|body| {
                Some(find(&self.meshes, &self.fragments, &kinds, body)?.ball(body))
            });
            Light::around(frame.eye.as_vec3(), balls)
        };
        queue.write_buffer(
            &self.globals,
            0,
            bytemuck::cast_slice(&globals(frame.view_projection, light)),
        );
        let drawn = |outline: &Outline| {
            let mut ghosts = frame.ghosts.iter();
            ghosts.any(|ghost| ghost.visual.mesh == Mesh::Custom(*outline))
        };
        self.custom.retain(|(outline, _)| drawn(outline));
        for ghost in frame.ghosts {
            if let Mesh::Custom(outline) = ghost.visual.mesh
                && self.custom.iter().all(|(known, _)| *known != outline)
            {
                let vertices = mesh::custom(&outline);
                let geometry = Geometry::new(device, queue, &vertices);
                self.custom.push((outline, geometry));
            }
        }
        let mut instances: Vec<Instance> = Vec::new();
        // Un intervalle d'instances par maillage, le sol en dernier.
        let mut ranges = Vec::new();
        for &kind in &kinds {
            let start = instances.len() as u32;
            instances.extend(
                frame
                    .bodies
                    .iter()
                    .filter(|body| body.visual.mesh == kind && opaque(body))
                    .map(|body| instance(model(body), body.visual.color, LIT)),
            );
            let ghosts = frame.ghosts.iter().filter(|g| g.visual.mesh == kind);
            instances.extend(ghosts.map(|g| instance(model(g), g.visual.color, GHOST)));
            if kind == Mesh::Sphere && frame.live.is_none() {
                let (center, radius) = sun::ball(frame.eye);
                let model = Mat4::from_scale_rotation_translation(
                    Vec3::splat(radius as f32),
                    Quat::IDENTITY,
                    center.as_vec3(),
                );
                instances.push(instance(model, sun::COLOR, FLAT));
            }
            ranges.push((start, instances.len() as u32));
        }
        // Un morceau par instance, après les formes standard.
        let mut pieces = Vec::new();
        for body in frame.bodies {
            if let Mesh::Fragment(number) = body.visual.mesh
                && opaque(body)
                && let Some((_, geometry)) = self.fragments.get(&number)
            {
                pieces.push((geometry, instances.len() as u32));
                instances.push(instance(model(body), body.visual.color, PIECE));
            }
        }
        for ghost in frame.ghosts {
            if let Mesh::Custom(outline) = ghost.visual.mesh
                && let Some((_, geometry)) = self.custom.iter().find(|(o, _)| *o == outline)
            {
                pieces.push((geometry, instances.len() as u32));
                instances.push(instance(model(ghost), ghost.visual.color, GHOST));
            }
        }
        if frame.live.is_none() {
            let ground = instances.len() as u32;
            instances.push(instance(Mat4::IDENTITY, [0.42, 0.47, 0.36], CHECKER));
            ranges.push((ground, ground + 1));
        }
        // Les corps transparents en dernier, du plus loin au plus proche, pour que
        // les couleurs se mélangent dans l'ordre. Le tri porte sur les centres :
        // il peut se tromper entre deux grandes pièces qui s'imbriquent.
        let mut through: Vec<(f32, &Drawn)> = frame
            .bodies
            .iter()
            .filter(|body| !opaque(body))
            .map(|body| {
                let depth = (frame.view_projection * body.position.as_vec3().extend(1.0)).w;
                (depth, body)
            })
            .collect();
        through.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut glazed = Vec::new();
        for (_, body) in through {
            if let Some(geometry) = find(&self.meshes, &self.fragments, &kinds, body) {
                glazed.push((geometry, instances.len() as u32));
                let look = body.visual;
                let flat = if look.mesh == Mesh::Puff { 1.0 } else { 0.0 };
                instances.push(instance(model(body), look.color, -look.opacity - flat));
            }
        }
        let needed = instances.len() as u64;
        if needed * size_of::<Instance>() as u64 > self.instances.size() {
            self.instances = instance_buffer(device, needed.next_power_of_two());
        }
        queue.write_buffer(&self.instances, 0, bytemuck::cast_slice(&instances));

        // Pixels vers coordonnées de l'écran, `y` vers le bas.
        let (width, height) = (frame.size.0.max(1) as f32, frame.size.1.max(1) as f32);
        let screen = Mat4::from_translation(Vec3::new(-1.0, 1.0, 0.5))
            * Mat4::from_scale(Vec3::new(2.0 / width, -2.0 / height, 1.0));
        queue.write_buffer(
            &self.screen,
            0,
            bytemuck::cast_slice(&globals(screen, Light::NONE)),
        );
        let text: Vec<Instance> = frame
            .quads
            .iter()
            .take(MAX_QUADS as usize)
            .map(|quad| {
                let half = Vec3::new(quad.width / 2.0, quad.height / 2.0, 0.1);
                let center = Vec3::new(quad.x + half.x, quad.y + half.y, 0.0);
                let model = Mat4::from_scale_rotation_translation(half, Quat::IDENTITY, center);
                instance(model, quad.color, FLAT)
            })
            .collect();
        queue.write_buffer(&self.text, 0, bytemuck::cast_slice(&text));

        if light != Light::NONE {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("ombres"),
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadows,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_pipeline(&self.cast);
            pass.set_bind_group(0, &self.cast_bind, &[]);
            pass.set_vertex_buffer(1, self.instances.slice(..));
            for (geometry, (start, end)) in self.meshes.iter().zip(&ranges) {
                if end > start {
                    pass.set_vertex_buffer(0, geometry.buffer.slice(..));
                    pass.draw(0..geometry.count, *start..*end);
                }
            }
            for &(geometry, index) in &pieces {
                pass.set_vertex_buffer(0, geometry.buffer.slice(..));
                pass.draw(0..geometry.count, index..index + 1);
            }
        }
        if frame.photo {
            let screen = (target, &self.depth);
            let mut pass = self.pass(encoder, screen, wgpu::LoadOp::Clear(SKY));
            self.backdrop.draw(&mut pass);
        } else {
            let small = self.enlarge.target().filter(|_| frame.live.is_none());
            let (color, depth) = small.unwrap_or((target, &self.depth));
            let mut pass = self.pass(encoder, (color, depth), wgpu::LoadOp::Clear(SKY));
            if let Some(live) = frame.live {
                live.draw(&mut pass);
                pass.set_pipeline(&self.pipeline);
            }
            pass.set_bind_group(0, &self.bind, &[]);
            pass.set_vertex_buffer(1, self.instances.slice(..));
            for (geometry, (start, end)) in self.meshes.iter().zip(ranges) {
                if end > start {
                    pass.set_vertex_buffer(0, geometry.buffer.slice(..));
                    pass.draw(0..geometry.count, start..end);
                }
            }
            for (geometry, index) in pieces {
                pass.set_vertex_buffer(0, geometry.buffer.slice(..));
                pass.draw(0..geometry.count, index..index + 1);
            }
            pass.set_pipeline(&self.clear);
            for (geometry, index) in glazed {
                pass.set_vertex_buffer(0, geometry.buffer.slice(..));
                pass.draw(0..geometry.count, index..index + 1);
            }
            drop(pass);
            if small.is_some() {
                self.enlarge.draw(encoder, target);
            }
        }
        if !text.is_empty() {
            // Seconde passe : la profondeur repart de zéro, le texte reste devant.
            let mut pass = self.pass(encoder, (target, &self.depth), wgpu::LoadOp::Load);
            pass.set_bind_group(0, &self.screen_bind, &[]);
            pass.set_vertex_buffer(0, self.meshes[0].buffer.slice(..));
            pass.set_vertex_buffer(1, self.text.slice(..));
            // Face par face dans l'ordre : l'ombre, tracée avant, reste dessous.
            pass.draw(0..self.meshes[0].count, 0..text.len() as u32);
        }
    }

    fn pass<'a>(
        &self,
        encoder: &'a mut wgpu::CommandEncoder,
        (target, depth): (&wgpu::TextureView, &wgpu::TextureView),
        load: wgpu::LoadOp<wgpu::Color>,
    ) -> wgpu::RenderPass<'a> {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("scène"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.pipeline);
        pass
    }
}
