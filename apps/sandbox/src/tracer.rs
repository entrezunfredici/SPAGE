//! La photo sur la carte graphique. Même modèle que `physics-optics`, qui reste la
//! référence, mais en `f32` : assez précis pour une image, pas pour une mesure.

use std::cell::Cell;
use std::error::Error;
use std::time::{Duration, Instant};

use engine_core::{DQuat, DVec3};
use physics_optics::{Scene, Spectral, Surface, Volume};

use crate::photo::{COLOURS, Lens, Light};
use crate::zones::{self, Zone};

/// Durée visée d'un envoi, qui calcule une bande de l'image : le système arrête une carte
/// occupée trop longtemps par une seule tâche (2 s sous Windows).
const TASK: Duration = Duration::from_millis(100);
const GROUP: u32 = 8;
/// Lignes du premier envoi, avant toute mesure.
const FIRST_LINES: u32 = 4 * GROUP;
/// Triangles à partir desquels un maillage a son propre arbre.
const MANY: usize = 16;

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

/// Pièces d'une scène, comme les lit `tracer.wgsl`.
pub struct Solids {
    /// Celles sans limite d'abord, puis les autres dans l'ordre de l'arbre.
    pub pieces: Vec<[Row; 4]>,
    /// Faces et triangles, puis l'arbre des zones.
    pub numbers: Vec<Row>,
    /// Pièces sans limite, première case de l'arbre, nombre de boîtes.
    pub zones: [u32; 3],
}

pub fn solids(scene: &Scene) -> Result<Solids, String> {
    let mut numbers: Vec<Row> = Vec::new();
    let (mut endless, mut limited, mut zones) = (Vec::new(), Vec::new(), Vec::new());
    for solid in scene.solids() {
        let first = numbers.len();
        // Première case et nombre de boîtes de l'arbre du maillage.
        let mut own = [0.0; 2];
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
                let (order, tree) = if triangles.len() < MANY {
                    ((0..triangles.len()).collect(), Vec::new())
                } else {
                    let around =
                        |(corners, _): &([DVec3; 3], DVec3)| Zone::around(corners.iter().copied());
                    zones::sort(&Vec::from_iter(triangles.iter().map(around)), 0)
                };
                for i in order {
                    let ([a, b, c], normal) = triangles[i];
                    numbers.extend([a, b - a, c - a, normal].map(|v| row(v, 0.0)));
                }
                own = [numbers.len() as f32, (tree.len() / 2) as f32];
                numbers.extend(tree);
                (3, 0.0, 0.0)
            }
        };
        let count = match solid.volume {
            Volume::Mesh(triangles) => triangles.len(),
            _ => numbers.len() - first,
        };
        let reach = if solid.reach.is_finite() {
            solid.reach * (1.0 + 1e-6)
        } else {
            -1.0
        };
        let piece = [
            row(solid.center, reach),
            turn(solid.rotation),
            [half as f32, radius as f32, own[0], own[1]],
            words([kind, first as u32, count as u32, solid.body as u32]),
        ];
        if !solid.reach.is_finite() {
            endless.push(piece);
            continue;
        }
        limited.push(piece);
        zones.push(match solid.volume {
            // Au plus près : la boule d'une longue poutre couvrirait ses voisines.
            Volume::Mesh(triangles) => {
                let corners = triangles.iter().flat_map(|(corners, _)| corners);
                Zone::around(corners.map(|&p| solid.center + solid.rotation * p))
            }
            _ => Zone {
                low: solid.center - DVec3::splat(solid.reach),
                high: solid.center + DVec3::splat(solid.reach),
            },
        });
    }
    let (order, tree) = zones::sort(&zones, endless.len());
    let place = [endless.len(), numbers.len(), tree.len() / 2].map(|v| v as u32);
    numbers.extend(tree);
    if numbers.is_empty() {
        numbers.push([0.0; 4]);
    }
    let mut pieces = endless;
    pieces.extend(order.into_iter().map(|i| limited[i]));
    Ok(Solids {
        pieces,
        numbers,
        zones: place,
    })
}

pub fn body(surface: &Surface, orientation: DQuat, film: bool) -> [Row; 5] {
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
        words([kind, u32::from(film), 0, 0]),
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
    zones: [u32; 3],
    size: (u32, u32),
    /// Lignes par envoi, ajustées à [`TASK`].
    lines: Cell<u32>,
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
        let Solids {
            pieces,
            numbers,
            zones,
        } = solids(scene)?;
        if pieces.is_empty() {
            return Err("scène vide".into());
        }
        let bodies: Vec<[Row; 5]> = scene
            .surfaces()
            .enumerate()
            .map(|(i, (surface, orientation))| body(surface, orientation, scene.air_film(i)))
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
            zones,
            name: info.name,
            device,
            queue,
            pipeline,
            bind,
            params,
            total,
            reading,
            size,
            lines: Cell::new(FIRST_LINES),
        })
    }

    /// Ajoute `count` passes à partir de la passe `first`, et attend leur fin.
    pub fn expose(&self, first: u32, count: u32) -> Result<(), Box<dyn Error>> {
        let (width, height) = self.size;
        let mut top = 0;
        while top < height {
            let start = Instant::now();
            let lines = self.lines.get().min(height - top);
            let mut params = [[0.0; 4]; 9];
            params[..7].copy_from_slice(&self.fixed);
            params[7] = words([width, height, first, count]);
            let [endless, tree, boxes] = self.zones;
            params[8] = words([top, endless, tree, boxes]);
            self.queue
                .write_buffer(&self.params, 0, bytemuck::cast_slice(&params));
            let mut encoder = self.device.create_command_encoder(&Default::default());
            {
                let mut pass = encoder.begin_compute_pass(&Default::default());
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &self.bind, &[]);
                pass.dispatch_workgroups(width.div_ceil(GROUP), lines.div_ceil(GROUP), 1);
            }
            self.queue.submit([encoder.finish()]);
            self.device.poll(wgpu::PollType::wait_indefinitely())?;
            top += lines;
            let (time, rows) = (start.elapsed(), self.lines.get());
            // Une dernière bande, plus courte, ne dit pas si l'on peut faire plus.
            if time > 2 * TASK {
                self.lines.set((rows / 2).next_multiple_of(GROUP));
            } else if time < TASK / 2 && lines == rows && rows < height {
                self.lines.set(2 * rows);
            }
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_triangle_of_a_mesh_is_in_one_leaf_of_its_tree() {
        // Une boule bosselée (convexe, elle deviendrait des faces), après une autre pièce qui décale les cases.
        let corner = |i: usize, j: usize| {
            let (a, b) = (i as f64 * 0.314_159, j as f64 * 0.314_159);
            let bump = 1.0 + 0.3 * a.sin() * (3.0 * b).cos();
            bump * DVec3::new(a.sin() * b.cos(), a.sin() * b.sin(), a.cos())
        };
        let mut triangles = Vec::new();
        for (i, j) in (0..10).flat_map(|i| (0..20).map(move |j| (i, j))) {
            let [p, q, r, s] = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(i, j)| {
                if i % 10 == 0 {
                    corner(i, 0)
                } else {
                    corner(i, j % 20)
                }
            });
            triangles.extend(
                [[p, q, r], [p, r, s]]
                    .into_iter()
                    .filter(|[a, b, c]| (*b - *a).cross(*c - *a).length() > 1e-9),
            );
        }
        let mut scene = Scene::new(1.0).unwrap();
        let matte = || Surface::Matte {
            albedo: Spectral::constant(0.5),
        };
        let cube = engine_core::Cuboid::new(DVec3::ONE).unwrap();
        (scene.add(&cube, DVec3::X * 5.0, DQuat::IDENTITY, matte())).unwrap();
        (scene.add_mesh(&triangles, DVec3::ZERO, DQuat::IDENTITY, matte())).unwrap();
        let solids = solids(&scene).unwrap();
        let mesh = |p: &&[Row; 4]| p[3][0].to_bits() == 3 && p[2][3] > 0.0;
        let [_, _, [_, _, tree, boxes], kind] = *solids.pieces.iter().find(mesh).unwrap();
        let (first, count) = (kind[1].to_bits() as usize, kind[2].to_bits() as usize);
        assert_eq!(count, triangles.len());
        assert_eq!(tree as usize, first + 4 * count);
        let mut found = vec![0; count];
        for node in 0..boxes as usize {
            let row = tree as usize + 2 * node;
            let [low, high] = [solids.numbers[row], solids.numbers[row + 1]];
            assert!(low[3] as usize > node && low[3] <= boxes);
            let leaf = high[3] as usize;
            for k in leaf / 8..leaf / 8 + leaf % 8 {
                found[k] += 1;
                let [a, ab, ac] = [0, 1, 2].map(|c| solids.numbers[first + 4 * k + c]);
                for axis in 0..3 {
                    for x in [a[axis], a[axis] + ab[axis], a[axis] + ac[axis]] {
                        assert!(low[axis] <= x && x <= high[axis]);
                    }
                }
            }
        }
        assert!(found.iter().all(|&times| times == 1), "{found:?}");
    }
}
