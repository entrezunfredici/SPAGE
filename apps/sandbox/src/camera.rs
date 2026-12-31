//! Caméra libre, dans le repère de la simulation (`+z` vers le haut).

use crate::scene::Kind;
use engine_core::DVec3;
use glam::camera::rh::{proj, view};
use glam::{Mat4, Vec3};

/// Champ vertical, en radians.
pub const FIELD_OF_VIEW: f32 = std::f32::consts::FRAC_PI_3;

#[derive(Clone, Copy)]
pub struct Camera {
    pub eye: DVec3,
    /// Lacet autour de `z`, en radians ; 0 regarde vers `+x`.
    yaw: f64,
    /// Tangage, positif vers le haut.
    pitch: f64,
}

impl Camera {
    /// Placée devant la scène, regardant vers `+y`.
    pub fn new() -> Self {
        Self {
            eye: DVec3::new(0.0, -4.5, 1.8),
            yaw: std::f64::consts::FRAC_PI_2,
            pitch: -0.2,
        }
    }

    /// De face, sauf si la scène se voit mieux de biais.
    pub fn for_scene(kind: Kind) -> Self {
        match kind {
            Kind::Circuit => Self::facing(DVec3::new(0.0, -2.3, 1.3), DVec3::new(-0.6, -0.75, 0.0)),
            Kind::Magnets => Self::facing(DVec3::new(0.2, -2.6, 1.6), DVec3::new(-0.7, -0.4, 0.0)),
            Kind::Solar => Self::facing(DVec3::new(-1.1, -2.6, 1.7), DVec3::new(-1.1, -0.75, 0.0)),
            Kind::Chip => Self::facing(DVec3::new(-0.2, -1.5, 1.0), DVec3::new(-0.3, -0.6, 0.0)),
            Kind::Transistor => {
                Self::facing(DVec3::new(-0.2, -1.6, 1.0), DVec3::new(-0.35, -0.55, 0.0))
            }
            Kind::Diode => Self::facing(DVec3::new(-0.3, -2.4, 2.0), DVec3::new(-0.6, -0.35, 0.0)),
            Kind::Radioactivity => {
                Self::facing(DVec3::new(-0.2, -1.9, 1.3), DVec3::new(-0.5, 0.2, 0.2))
            }
            // Le texte est en haut : le dessin passe dessous.
            Kind::Reactor | Kind::Chicago => {
                Self::facing(DVec3::new(-0.1, -0.85, 1.15), DVec3::new(-0.1, 0.0, 0.7))
            }
            Kind::Fusion | Kind::Plasma => {
                Self::facing(DVec3::new(-0.6, -2.9, 2.2), DVec3::new(-0.6, 0.0, 1.3))
            }
            Kind::Instability => {
                Self::facing(DVec3::new(-0.3, -2.9, 1.6), DVec3::new(-0.3, 0.0, 1.6))
            }
            Kind::Coil => Self::facing(DVec3::new(0.0, -1.5, 1.1), DVec3::new(-0.6, 0.0, 0.0)),
            Kind::Wheel => Self::facing(DVec3::new(-0.1, -0.9, 1.1), DVec3::new(-0.45, 0.05, 0.1)),
            Kind::Engine => Self::facing(DVec3::new(2.6, -2.2, 2.3), DVec3::Z * 1.4),
            // Le texte est en haut : le dessin passe dessous, de près.
            Kind::Molecule => Self::facing(DVec3::new(0.0, -2.6, 2.05), DVec3::new(0.0, 0.0, 2.05)),
            // Le texte est à gauche : le dessin passe à droite.
            Kind::Gravitation | Kind::Relativity => {
                Self::facing(DVec3::new(-0.9, -3.6, 1.8), DVec3::new(-0.9, 0.0, 1.8))
            }
            _ => Self::new(),
        }
    }

    /// Placée en `eye`, regardant `target`.
    pub fn facing(eye: DVec3, target: DVec3) -> Self {
        let ahead = target - eye;
        Self {
            eye,
            yaw: ahead.y.atan2(ahead.x),
            pitch: ahead.z.atan2(ahead.x.hypot(ahead.y)),
        }
    }

    /// À la part `way` du chemin vers `other`, en tournant du côté le plus court.
    pub fn toward(&self, other: &Self, way: f64) -> Self {
        use std::f64::consts::{PI, TAU};
        let turn = (other.yaw - self.yaw + PI).rem_euclid(TAU) - PI;
        Self {
            eye: self.eye.lerp(other.eye, way),
            yaw: self.yaw + way * turn,
            pitch: self.pitch + way * (other.pitch - self.pitch),
        }
    }

    pub fn forward(&self) -> DVec3 {
        let flat = self.pitch.cos();
        DVec3::new(
            self.yaw.cos() * flat,
            self.yaw.sin() * flat,
            self.pitch.sin(),
        )
    }

    /// Rotation à la souris, en pixels.
    pub fn look(&mut self, dx: f64, dy: f64) {
        const SENSITIVITY: f64 = 0.0025;
        self.yaw -= dx * SENSITIVITY;
        self.pitch = (self.pitch - dy * SENSITIVITY).clamp(-1.5, 1.5);
    }

    /// Déplacement horizontal (avant, droite) et vertical, en mètres.
    pub fn walk(&mut self, ahead: f64, right: f64, up: f64) {
        let forward = DVec3::new(self.yaw.cos(), self.yaw.sin(), 0.0);
        let side = DVec3::new(self.yaw.sin(), -self.yaw.cos(), 0.0);
        self.eye += forward * ahead + side * right + DVec3::Z * up;
        // On ne passe pas sous le sol.
        self.eye.z = self.eye.z.max(0.2);
    }

    /// Projection × vue. La conversion en `f32` est faite ici, pour le GPU.
    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        let eye: Vec3 = self.eye.as_vec3();
        let view = view::look_to_mat4(eye, self.forward().as_vec3(), Vec3::Z);
        // Convention WebGPU : `y` vers le haut, profondeur de 0 à 1.
        let projection = proj::directx::perspective(FIELD_OF_VIEW, aspect, 0.05, 800.0);
        projection * view
    }
}
