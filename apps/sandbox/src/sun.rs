//! Soleil provisoire : un gros disque lumineux fixe dans le ciel, commun à
//! l'affichage ordinaire et à la photo. Il sera remplacé par un vrai astre quand la
//! scène aura des planètes.

use engine_core::DVec3;

/// Vers le soleil (non normalisé) : à gauche du point de départ, un peu derrière,
/// à une trentaine de degrés au-dessus de l'horizon.
const TOWARD: DVec3 = DVec3::new(-0.8, -0.25, 0.5);

/// Rayon apparent, en radians : dix fois le vrai, pour se voir de loin et donner
/// des ombres douces.
pub const HALF_ANGLE: f64 = 0.0465;

/// Couleur du disque à l'écran.
pub const COLOR: [f32; 3] = [1.0, 0.97, 0.85];

/// Direction unitaire vers le soleil.
pub fn direction() -> DVec3 {
    TOWARD.normalize()
}

/// Boule à dessiner autour de `eye` pour figurer le soleil : centre et rayon.
/// Plus loin que le bord du sol, plus près que la limite de la caméra.
pub fn ball(eye: DVec3) -> (DVec3, f64) {
    const DISTANCE: f64 = 600.0;
    (eye + DISTANCE * direction(), DISTANCE * HALF_ANGLE.sin())
}
