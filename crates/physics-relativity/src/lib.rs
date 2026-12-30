//! Relativité : restreinte ([`special`]), et ce que la relativité générale prédit
//! autour d'un astre rond ([`schwarzschild`]) ou en rotation ([`kerr`]), et les
//! ondes de deux corps en orbite ([`waves`]). Unités SI.
//! Fiches : `.agents/knowledge/physics/relativity/`.

pub mod kerr;
pub mod schwarzschild;
pub mod special;
pub mod waves;

/// Vitesse de la lumière dans le vide, m/s (exacte).
pub const C: f64 = 299_792_458.0;
