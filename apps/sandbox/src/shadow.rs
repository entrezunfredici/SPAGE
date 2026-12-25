//! Ombres de l'affichage ordinaire : la scène vue du soleil, en profondeur seulement.
//! Un point plus loin du soleil que ce que cette image montre est à l'ombre.

use glam::{Mat4, Vec3, Vec4};

use crate::render::DEPTH;
use crate::sun;

/// Côté de l'image vue du soleil, en pixels.
const SIZE: u32 = 2048;
/// Les corps plus loin de la caméra, en m, ne portent pas d'ombre : l'image doit
/// rester fine.
const REACH: f32 = 60.0;
/// Pixels laissés au bord, pour adoucir les contours.
const MARGIN: f32 = 4.0;

/// Cadre de l'image vue du soleil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    pub projection: Mat4,
    /// Côté d'un pixel, en m ; 0 : aucune ombre.
    pub texel: f32,
}

impl Light {
    pub const NONE: Self = Self {
        projection: Mat4::IDENTITY,
        texel: 0.0,
    };

    /// Cadre qui contient ces boules (centre, rayon). Les rayons du soleil sont
    /// parallèles : les ombres tombent dans le même cadre que les corps.
    pub fn around(eye: Vec3, balls: impl Iterator<Item = (Vec3, f32)>) -> Self {
        let toward = sun::direction().as_vec3();
        let right = Vec3::Z.cross(toward).normalize();
        let up = toward.cross(right);
        let (mut low, mut high) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for (center, radius) in balls {
            if center.distance(eye) - radius > REACH {
                continue;
            }
            let seen = Vec3::new(right.dot(center), up.dot(center), toward.dot(center));
            low = low.min(seen - radius);
            high = high.max(seen + radius);
        }
        if !(low.is_finite() && high.is_finite()) {
            return Self::NONE;
        }
        // Taille par paliers et centre sur la grille des pixels : les contours ne
        // tremblent pas quand un corps bouge.
        let span = (high - low).truncate().max_element().max(0.1);
        let side = 2.0_f32.powf((2.0 * span.log2()).ceil() / 2.0);
        let texel = side / (SIZE as f32 - 2.0 * MARGIN - 2.0);
        let center = ((low + high) / 2.0 / texel).round() * texel;
        let half = texel * SIZE as f32 / 2.0;
        let depth = high.z - low.z;
        let rows = [
            (right / half).extend(-center.x / half),
            (up / half).extend(-center.y / half),
            (-toward / depth).extend(high.z / depth),
            Vec4::W,
        ];
        Self {
            projection: Mat4::from_cols(rows[0], rows[1], rows[2], rows[3]).transpose(),
            texel,
        }
    }
}

/// Image de profondeur vue du soleil, et de quoi la comparer.
pub fn map(device: &wgpu::Device) -> (wgpu::TextureView, wgpu::Sampler) {
    let view = device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("ombres"),
            size: wgpu::Extent3d {
                width: SIZE,
                height: SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        })
        .create_view(&wgpu::TextureViewDescriptor::default());
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("ombres"),
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        compare: Some(wgpu::CompareFunction::LessEqual),
        ..Default::default()
    });
    (view, sampler)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_frame_holds_the_bodies_and_their_shadows() {
        let balls = [
            (Vec3::new(3.0, -2.0, 4.0), 0.5),
            (Vec3::new(-6.0, 1.0, 0.3), 0.3),
            // Trop loin : ignorée.
            (Vec3::new(500.0, 0.0, 1.0), 1.0),
        ];
        let light = Light::around(Vec3::ZERO, balls.into_iter());
        assert!(light.texel > 0.0 && light.texel < 0.02, "{}", light.texel);
        let toward = sun::direction().as_vec3();
        for (center, radius) in &balls[..2] {
            // Où l'ombre de son centre touche le sol.
            let shadow = *center - toward * (center.z / toward.z);
            let (top, ground) = (
                light.projection.transform_point3(*center),
                light.projection.transform_point3(shadow),
            );
            assert!((top - ground).truncate().length() < 1e-4);
            assert!(ground.z > top.z);
            for axis in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z] {
                let p = light.projection.transform_point3(*center + *radius * axis);
                assert!(p.truncate().abs().max_element() < 1.0, "{p}");
                assert!((-1e-4..=1.0001).contains(&p.z), "{p}");
            }
        }
        assert_eq!(
            Light::around(Vec3::ZERO, std::iter::empty()),
            Light::NONE,
            "rien à éclairer"
        );
    }
}
