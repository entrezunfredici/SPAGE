//! La photo sur la carte graphique. Même modèle que `physics-optics`, qui reste la
//! référence, mais en `f32` : assez précis pour une image, pas pour une mesure.

use std::error::Error;

use engine_core::{DQuat, DVec3};
use physics_optics::{Scene, Spectral, Surface, Volume};

use crate::photo::{COLOURS, Lens, Light};

/// Bandes d'une image, envoyées l'une après l'autre : le système arrête une carte
/// occupée trop longtemps par une seule tâche.
const BANDS: u32 = 4;
const GROUP: u32 = 8;

pub type Row = [f32; 4];

pub fn row(v: DVec3, w: f64) -> Row {
    [v.x as f32, v.y as f32, v.z as f32, w as f32]
}

pub fn turn(q: DQuat) -> Row {
    [q.x as f32, q.y as f32, q.z as f32, q.w as f32]
}

pub fn words(values: [u32; 4]) -> Row {
    values.map(f32::from_bits)
}

fn colours(value: &Spectral) -> Row {
    let [r, g, b] = COLOURS.map(|wavelength| value.at(wavelength) as f32);
    [r, g, b, 0.0]
}

/// Pièces, puis faces et triangles, comme les lit `tracer.wgsl`.
pub fn solids(scene: &Scene) -> Result<(Vec<[Row; 4]>, Vec<Row>), String> {
    let mut numbers: Vec<Row> = Vec::new();
    let mut pieces = Vec::new();
    for solid in scene.solids() {
        let first = numbers.len();
        let (kind, half, radius) = match solid.volume {
            Volume::Sphere(radius) => (0, 0.0, *radius),
            Volume::Cylinder(half, radius) => (1, *half, *radius),
            Volume::Capsule(..) => return Err("capsule non prise en charge".into()),
            Volume::Faces(faces) => {
                numbers.extend(
                    faces
                        .iter()
                        .map(|&(normal, distance)| row(normal, distance)),
                );
                (2, 0.0, 0.0)
            }
            Volume::Mesh(triangles) => {
                for &([a, b, c], normal) in triangles {
                    numbers.extend([a, b - a, c - a, normal].map(|v| row(v, 0.0)));
                }
                (3, 0.0, 0.0)
            }
        };
        let count = (numbers.len() - first) / if kind == 3 { 4 } else { 1 };
        let reach = if solid.reach.is_finite() {
            solid.reach * (1.0 + 1e-6)
        } else {
            -1.0
        };
        pieces.push([
            row(solid.center, reach),
            turn(solid.rotation),
            [half as f32, radius as f32, 0.0, 0.0],
            words([kind, first as u32, count as u32, solid.body as u32]),
        ]);
    }
    Ok((pieces, numbers))
}

pub fn body(surface: &Surface, orientation: DQuat) -> [Row; 5] {
    let nothing = [0.0; 4];
    let (kind, index, second, finish) = match surface {
        Surface::Transparent { index, absorption } => {
            (0, colours(index), colours(absorption), nothing)
        }
        Surface::Metal {
            index,
            extinction,
            finish,
        } => {
            let (along, across) = finish.slopes();
            let finish = [along as f32, across as f32, 0.0, 0.0];
            (1, colours(index), colours(extinction), finish)
        }
        Surface::Matte { albedo } => (2, nothing, colours(albedo), nothing),
    };
    [
        index,
        second,
        turn(orientation),
        finish,
        words([kind, 0, 0, 0]),
    ]
}

/// Caméra, soleil et ciel : le début des réglages de `tracer.wgsl`.
pub fn lighting(lens: &Lens, light: &Light) -> [Row; 7] {
    let paint = |[r, g, b]: [f64; 3], w: f64| row(DVec3::new(r, g, b), w);
    let cosine = light.half_angle.cos();
    // 1 − cos a, sans perte de précision.
    let solid = 2.0 * std::f64::consts::TAU * (light.half_angle / 2.0).sin().powi(2);
    [
        row(lens.eye, 0.0),
        row(lens.forward, 0.0),
        row(lens.right, 0.0),
        row(lens.up, 0.0),
        row(light.direction, cosine),
        paint(light.sun, solid),
        paint(light.sky, 0.0),
    ]
}

pub struct Tracer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: wgpu::ComputePipeline,
    bind: wgpu::BindGroup,
    params: wgpu::Buffer,
    total: wgpu::Buffer,
    reading: wgpu::Buffer,
    /// Réglages fixes : caméra, soleil, ciel.
    fixed: [Row; 7],
    pieces: u32,
    size: (u32, u32),
    /// Nom de la carte.
    pub name: String,
}

impl Tracer {
    pub fn new(
        scene: &Scene,
        lens: &Lens,
        light: &Light,
        size: (u32, u32),
    ) -> Result<Self, Box<dyn Error>> {
        let (pieces, mut numbers) = solids(scene)?;
        if pieces.is_empty() {
            return Err("scène vide".into());
        }
        if numbers.is_empty() {
            numbers.push([0.0; 4]);
        }
        let bodies: Vec<[Row; 5]> = scene
            .surfaces()
            .map(|(surface, orientation)| body(surface, orientation))
            .collect();

        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let options = wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..Default::default()
        };
        let adapter = pollster::block_on(instance.request_adapter(&options))?;
        let info = adapter.get_info();
        if info.device_type == wgpu::DeviceType::Cpu {
            return Err("pas de carte graphique".into());
        }
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                required_limits: adapter.limits(),
                ..Default::default()
            }))?;
        let bytes = u64::from(size.0) * u64::from(size.1) * size_of::<Row>() as u64;
        if bytes > device.limits().max_buffer_size {
            return Err("image trop grande pour la carte graphique".into());
        }
        let buffer = |size: u64, usage| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("photo"),
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let filled = |data: &[u8]| {
            let usage = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST;
            let made = buffer(data.len() as u64, usage);
            queue.write_buffer(&made, 0, data);
            made
        };
        let params = buffer(
            size_of::<[Row; 9]>() as u64,
            wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        );
        let total = buffer(
            bytes,
            wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        );
        let reading = buffer(
            bytes,
            wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        );
        let inputs = [
            filled(bytemuck::cast_slice(&pieces)),
            filled(bytemuck::cast_slice(&bodies)),
            filled(bytemuck::cast_slice(&numbers)),
        ];
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("photo"),
            source: wgpu::ShaderSource::Wgsl(include_str!("tracer.wgsl").into()),
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("photo"),
            layout: None,
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let entries: Vec<_> = [&params, &inputs[0], &inputs[1], &inputs[2], &total]
            .into_iter()
            .enumerate()
            .map(|(binding, buffer)| wgpu::BindGroupEntry {
                binding: binding as u32,
                resource: buffer.as_entire_binding(),
            })
            .collect();
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("photo"),
            layout: &pipeline.get_bind_group_layout(0),
            entries: &entries,
        });
        Ok(Self {
            fixed: lighting(lens, light),
            pieces: pieces.len() as u32,
            name: info.name,
            device,
            queue,
            pipeline,
            bind,
            params,
            total,
            reading,
            size,
        })
    }

    /// Ajoute `count` passes à partir de la passe `first`, et attend leur fin.
    pub fn expose(&self, first: u32, count: u32) -> Result<(), Box<dyn Error>> {
        let (width, height) = self.size;
        let rows = height.div_ceil(BANDS).next_multiple_of(GROUP);
        for top in (0..height).step_by(rows as usize) {
            let mut params = [[0.0; 4]; 9];
            params[..7].copy_from_slice(&self.fixed);
            params[7] = words([width, height, first, count]);
            params[8] = words([top, self.pieces, 0, 0]);
            self.queue
                .write_buffer(&self.params, 0, bytemuck::cast_slice(&params));
            let mut encoder = self.device.create_command_encoder(&Default::default());
            {
                let mut pass = encoder.begin_compute_pass(&Default::default());
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &self.bind, &[]);
                let lines = rows.min(height - top);
                pass.dispatch_workgroups(width.div_ceil(GROUP), lines.div_ceil(GROUP), 1);
            }
            self.queue.submit([encoder.finish()]);
        }
        self.device.poll(wgpu::PollType::wait_indefinitely())?;
        Ok(())
    }

    /// Somme des passes finies, pixel par pixel.
    pub fn read(&self) -> Result<Vec<[f32; 3]>, Box<dyn Error>> {
        let mut encoder = self.device.create_command_encoder(&Default::default());
        encoder.copy_buffer_to_buffer(&self.total, 0, &self.reading, 0, self.reading.size());
        self.queue.submit([encoder.finish()]);
        let slice = self.reading.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        self.device.poll(wgpu::PollType::wait_indefinitely())?;
        let pixels = {
            let mapped = slice.get_mapped_range()?;
            let rows: &[Row] = bytemuck::cast_slice(&mapped);
            rows.iter().map(|&[r, g, b, _]| [r, g, b]).collect()
        };
        self.reading.unmap();
        Ok(pixels)
    }
}
