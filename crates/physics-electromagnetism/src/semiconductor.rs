//! Semi-conducteurs dopés et jonction P-N : loi de Shockley, cellule au soleil.
//!
//! Voir `.agents/knowledge/physics/electromagnetism/semiconductors.md`.

use crate::{Branch, ElectricError, Flow, solve};

/// `k / q`, en V/K.
const THERMAL: f64 = 8.617_333e-5;
/// Température des densités de saturation données, en K.
const REFERENCE: f64 = 300.0;
/// Courant d'une cellule au silicium face au soleil (A/m²) : 40 mA/cm² sous 1000 W/m².
const PHOTOCURRENT: f64 = 400.0;
/// Conductance gardée en parallèle (S), pour qu'une jonction bloquée relie encore ses nœuds.
const LEAK: f64 = 1e-9;
/// Tours au plus de la méthode de Newton.
const TURNS: usize = 100;

/// Matière d'un semi-conducteur.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Semiconductor {
    name: &'static str,
    /// Largeur de la bande interdite, en eV.
    gap: f64,
    /// Densité de courant de saturation à 300 K, en A/m².
    saturation: f64,
    /// Facteur d'idéalité : 1 pour la diffusion seule, 2 pour la recombinaison.
    ideality: f64,
    /// Courant au soleil, en A/m² de jonction.
    photo: f64,
    /// Part de la puissance électrique rendue en lumière.
    light: f64,
}

const SILICON: Semiconductor = Semiconductor {
    name: "SILICIUM",
    gap: 1.12,
    // q nᵢ² (Dn/(Ln NA) + Dp/(Lp ND)) pour un dopage de 10¹⁶ cm⁻³.
    saturation: 2e-8,
    ideality: 1.0,
    photo: PHOTOCURRENT,
    light: 0.0,
};
/// Les densités des DEL sont ajustées : 2,1 V et 3,2 V à la densité de courant d'une puce.
const RED: Semiconductor = Semiconductor {
    name: "DEL ROUGE",
    gap: 1.9,
    saturation: 5.1e-13,
    ideality: 2.0,
    photo: 0.0,
    light: 0.3,
};
const BLUE: Semiconductor = Semiconductor {
    name: "DEL BLEUE",
    gap: 2.75,
    saturation: 3e-22,
    ideality: 2.0,
    photo: 0.0,
    light: 0.3,
};

impl Semiconductor {
    /// Matière dopée du catalogue, et vrai si elle est de type P.
    pub fn doped(name: &str) -> Option<(Self, bool)> {
        Some(match name {
            "SILICIUM P" => (SILICON, true),
            "SILICIUM N" => (SILICON, false),
            "ALINGAP P" => (RED, true),
            "ALINGAP N" => (RED, false),
            "INGAN P" => (BLUE, true),
            "INGAN N" => (BLUE, false),
            _ => return None,
        })
    }

    /// Nom de la jonction.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// Part de la puissance électrique d'une jonction passante rendue en lumière.
    pub fn light(&self) -> f64 {
        self.light
    }

    /// Jonction de cette matière (côté P) avec `other` (côté N), d'aire `area` (m²) à `t` (K),
    /// recevant `sun` (de 0 à 1) du plein soleil. Entre deux matières différentes, celle de
    /// plus large bande l'emporte.
    pub fn junction(&self, other: &Self, area: f64, t: f64, sun: f64) -> Junction {
        let wide = if other.gap > self.gap { other } else { self };
        // nᵢ² ∝ T³ e^(−Eg/kT) : une jonction chaude laisse passer bien plus.
        let warm = (t / REFERENCE).powi(3)
            * (-wide.gap / (THERMAL * wide.ideality) * (1.0 / t - 1.0 / REFERENCE)).exp();
        Junction {
            saturation: wide.saturation * area * warm,
            slope: wide.ideality * THERMAL * t,
            photo: self.photo.min(other.photo) * area * sun,
        }
    }
}

/// Une jonction : `I = I_s (e^(V / V_T) − 1) − I_photo`, `V` allant du côté P au côté N.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Junction {
    /// Courant de saturation, en A.
    pub saturation: f64,
    /// `n k T / q`, en V.
    pub slope: f64,
    /// Courant que la lumière fait passer à rebours, en A.
    pub photo: f64,
}

impl Junction {
    /// Courant (A) sous la tension `volts`, et sa pente (S).
    pub fn current(&self, volts: f64) -> (f64, f64) {
        let e = (volts / self.slope).min(200.0).exp();
        (
            self.saturation * (e - 1.0) - self.photo + LEAK * volts,
            self.saturation * e / self.slope + LEAK,
        )
    }

    /// La tension essayée au tour suivant : l'exponentielle est abordée par son logarithme,
    /// comme dans SPICE, pour ne pas partir au loin.
    fn limited(&self, new: f64, old: f64) -> f64 {
        let slope = self.slope;
        let knee = slope * (slope / (std::f64::consts::SQRT_2 * self.saturation)).ln();
        if new <= knee || (new - old).abs() <= 2.0 * slope {
            new
        } else if old <= 0.0 {
            slope * (new / slope).ln()
        } else if new > old {
            old + slope * (1.0 + (new - old) / slope).ln()
        } else {
            knee.min(new.max(old - 2.0 * slope))
        }
    }
}

/// Une jonction dans un réseau : sa branche, et vrai si le côté N est à son départ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Diode {
    /// Rang de sa branche.
    pub branch: usize,
    /// Vrai si le côté N est au départ de la branche.
    pub reversed: bool,
    /// Sa loi.
    pub junction: Junction,
    /// Tension (V) d'où partir, puis tension trouvée, du côté P au côté N.
    pub volts: f64,
}

/// Potentiels et courants d'un réseau qui contient des jonctions, par la méthode de Newton. Les
/// branches des jonctions sont laissées linéarisées à la solution.
pub fn solve_junctions(
    nodes: usize,
    branches: &mut [Branch],
    fed: &[f64],
    diodes: &mut [Diode],
) -> Result<Flow, ElectricError> {
    for _ in 0..TURNS {
        for diode in diodes.iter() {
            let (current, slope) = diode.junction.current(diode.volts);
            let sign = if diode.reversed { -1.0 } else { 1.0 };
            let branch = &mut branches[diode.branch];
            branch.resistance = 1.0 / slope;
            branch.emf = sign * (current - slope * diode.volts) / slope;
        }
        let flow = solve(nodes, branches, fed)?;
        let mut settled = true;
        for diode in diodes.iter_mut() {
            let [a, b] = branches[diode.branch].ends.map(|end| flow.potentials[end]);
            let new = if diode.reversed { b - a } else { a - b };
            if (new - diode.volts).abs() > 1e-7 {
                settled = false;
                diode.volts = diode.junction.limited(new, diode.volts);
            }
        }
        if settled {
            return Ok(flow);
        }
    }
    Err(ElectricError::InvalidInput("jonction sans solution"))
}
