//! Rendu sans fenêtre dans une image PNG, pour vérifier l'affichage.

use std::collections::BTreeMap;
use std::error::Error;
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;
use std::sync::Arc;

use crate::build::{Brush, Mode};
use crate::camera::Camera;
use crate::hud;
use crate::mesh::Vertex;
use crate::render::{Frame, Renderer};
use crate::scene::View;

const WIDTH: u32 = 960;
const HEIGHT: u32 = 540;
pub const SIZE: (u32, u32) = (WIDTH, HEIGHT);
pub const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;

pub fn save(
    scene: &View,
    camera: &Camera,
    brush: &Brush,
    help: bool,
    path: &Path,
) -> Result<(), Box<dyn Error>> {
    let bodies: Vec<_> = scene.drawn(false).collect();
    let status = hud::Status {
        brush,
        mode: Mode::Form,
        drilling: false,
        choosing: false,
        placing: None,
        holding: false,
        carried: None,
        naming: None,
        sizes: None,
        message: "",
        help,
        stress: false,
    };
    let lines = hud::lines(scene, &status);
    let ghosts = Vec::from_iter(scene.preview(brush, camera.eye, camera.forward()));
    let quads = hud::layout(&lines, WIDTH as f32, HEIGHT as f32, true);
    let frame = Frame {
        view_projection: camera.view_projection(WIDTH as f32 / HEIGHT as f32),
        eye: camera.eye,
        bodies: &bodies,
        ghosts: &ghosts,
        quads: &quads,
        photo: false,
        live: None,
        size: SIZE,
    };
    let pixels = render(scene.fragments(), &frame, None)?;
    write_png(File::create(path)?, &pixels, SIZE)
}

/// Dessine une image de taille [`SIZE`] et rend ses octets RVBA (sRVB). `photo` :
/// image de même taille à envoyer d'abord à la carte.
pub fn render(
    fragments: &BTreeMap<u64, Arc<[Vertex]>>,
    frame: &Frame<'_>,
    photo: Option<&[u8]>,
) -> Result<Vec<u8>, Box<dyn Error>> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    let adapter =
        pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))?;
    let (device, queue) =
        pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default()))?;
    let mut renderer = Renderer::new(&device, &queue, FORMAT, WIDTH, HEIGHT);
    renderer.sync(&device, &queue, fragments);
    if let Some(pixels) = photo {
        renderer.set_photo(&device, &queue, pixels, SIZE);
    }
    capture(&device, &queue, |encoder, view| {
        renderer.draw(&device, &queue, encoder, view, frame);
    })
}

/// Ce que `draw` dessine dans une image de taille [`SIZE`], en octets RVBA (sRVB).
pub fn capture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    draw: impl FnOnce(&mut wgpu::CommandEncoder, &wgpu::TextureView),
) -> Result<Vec<u8>, Box<dyn Error>> {
    let size = wgpu::Extent3d {
        width: WIDTH,
        height: HEIGHT,
        depth_or_array_layers: 1,
    };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("capture"),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    // Les lignes copiées doivent être alignées sur 256 octets.
    let row = (4 * WIDTH).div_ceil(256) * 256;
    let output = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("pixels"),
        size: u64::from(row * HEIGHT),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });

    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
    draw(&mut encoder, &view);
    encoder.copy_texture_to_buffer(
        texture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &output,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(row),
                rows_per_image: None,
            },
        },
        size,
    );
    queue.submit([encoder.finish()]);

    let slice = output.slice(..);
    slice.map_async(wgpu::MapMode::Read, |_| {});
    device.poll(wgpu::PollType::wait_indefinitely())?;
    let mapped = slice.get_mapped_range()?;
    Ok(mapped
        .chunks(row as usize)
        .flat_map(|line| line[..4 * WIDTH as usize].iter().copied())
        .collect())
}

/// Écrit une image RVBA (sRVB) au format PNG.
pub fn write_png(
    file: File,
    pixels: &[u8],
    (width, height): (u32, u32),
) -> Result<(), Box<dyn Error>> {
    let mut png = png::Encoder::new(BufWriter::new(file), width, height);
    png.set_color(png::ColorType::Rgba);
    png.set_depth(png::BitDepth::Eight);
    png.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    png.write_header()?.write_image_data(pixels)?;
    Ok(())
}
