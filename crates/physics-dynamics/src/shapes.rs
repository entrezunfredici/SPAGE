//! Dimensions que les lois lisent dans la forme du corps.

use engine_core::{BodyState, Shape};

use crate::Piece;

const NEEDS_SPHERE: &str = "ce modèle attend un corps de forme sphérique";
const NEEDS_PIECES: &str =
    "ce modèle attend une boule, une capsule, un cylindre, un pavé ou leur assemblage";
const NEEDS_VOLUME: &str = "ce modèle attend une forme de volume connu";

/// Diamètre de la sphère. Le moteur a contrôlé la forme avant l'évaluation.
pub(crate) fn diameter(body: &BodyState<'_>) -> f64 {
    2.0 * body
        .shape
        .and_then(|shape| shape.sphere_radius())
        .expect(NEEDS_SPHERE)
}

/// Volume de la forme, contrôlée de la même manière.
pub(crate) fn volume(body: &BodyState<'_>) -> f64 {
    body.shape
        .and_then(|shape| shape.volume())
        .expect(NEEDS_VOLUME)
}

pub(crate) fn require_sphere(shape: Option<&dyn Shape>) -> Result<(), &'static str> {
    shape
        .and_then(|shape| shape.sphere_radius())
        .map(|_| ())
        .ok_or(NEEDS_SPHERE)
}

pub(crate) fn require_volume(shape: Option<&dyn Shape>) -> Result<(), &'static str> {
    shape
        .and_then(|shape| shape.volume())
        .map(|_| ())
        .ok_or(NEEDS_VOLUME)
}

/// Formes simples qui composent le corps, contrôlées de la même manière.
pub(crate) fn pieces(body: &BodyState<'_>) -> Vec<Piece> {
    body.shape
        .and_then(|shape| shape.primitives())
        .expect(NEEDS_PIECES)
}

pub(crate) fn require_pieces(shape: Option<&dyn Shape>) -> Result<(), &'static str> {
    shape
        .and_then(|shape| shape.primitives())
        .map(|_| ())
        .ok_or(NEEDS_PIECES)
}
