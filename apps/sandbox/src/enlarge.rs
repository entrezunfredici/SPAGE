//! Scène dessinée dans une image plus petite que la fenêtre, puis agrandie : moins de
//! pixels à calculer quand la carte graphique ne suit pas. Le texte reste net.

use crate::render::depth_view;

/// L'image réduite et sa profondeur.
struct Small {
    size: (u32, u32),
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
    bind: wgpu::BindGroup,
}

pub struct Enlarge {
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    format: wgpu::TextureFormat,
    small: Option<Small>,
}

impl Enlarge {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("agrandir"),
            source: wgpu::ShaderSource::Wgsl(include_str!("enlarge.wgsl").into()),
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("agrandir"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vertex"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            depth_stencil: None,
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
            pipeline,
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("agrandir"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                ..Default::default()
            }),
            format,
            small: None,
        }
    }

    /// Taille de l'image réduite ; `None` : dessiner à la taille de la fenêtre.
    pub fn set(&mut self, device: &wgpu::Device, size: Option<(u32, u32)>) {
        if self.small.as_ref().map(|small| small.size) == size {
            return;
        }
        self.small = size.map(|(width, height)| {
            let texture = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("image réduite"),
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: self.format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let color = texture.create_view(&Default::default());
            let entries = [
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
            ];
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("agrandir"),
                layout: &self.pipeline.get_bind_group_layout(0),
                entries: &entries,
            });
            Small {
                size: (width, height),
                color,
                depth: depth_view(device, width, height),
                bind,
            }
        });
    }

    /// Couleur et profondeur où dessiner la scène, si l'image est réduite.
    pub fn target(&self) -> Option<(&wgpu::TextureView, &wgpu::TextureView)> {
        self.small
            .as_ref()
            .map(|small| (&small.color, &small.depth))
    }

    /// Agrandit l'image réduite dans `target`.
    pub fn draw(&self, encoder: &mut wgpu::CommandEncoder, target: &wgpu::TextureView) {
        let Some(small) = &self.small else {
            return;
        };
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("agrandir"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            ..Default::default()
        });
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, &small.bind, &[]);
        pass.draw(0..3, 0..1);
    }
}
