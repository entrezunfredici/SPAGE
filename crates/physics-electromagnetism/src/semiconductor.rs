//! Semi-conducteurs dopés et jonction P-N : loi de Shockley, cellule au soleil.
//!
//! Voir `.agents/knowledge/physics/electromagnetism/semiconductors.md`.

use crate::{Branch, ElectricError, Flow, solve};

/// `k / q`, en V/K.
const THERMAL: f64 = 8.617_333e-5;
/// Température des densités de saturation données, en K.
const REFERENCE: f64 = 300.0;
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
    /// Courant de tous les photons du soleil plus énergiques que la bande (A/m²), spectre
    /// ASTM G173 global, 1000 W/m².
    sunlit: f64,
    /// Part des photons assez énergiques qui donnent une charge.
    collected: f64,
    /// Part de la puissance électrique rendue en lumière.
    light: f64,
}

const SILICON: Semiconductor = Semiconductor {
    name: "SILICIUM",
    gap: 1.12,
    // q nᵢ² (Dn/(Ln NA) + Dp/(Lp ND)) pour un dopage de 10¹⁶ cm⁻³.
    saturation: 2e-8,
    ideality: 1.0,
    sunlit: 438.1,
    // 40 mA/cm² au soleil.
    collected: 0.913,
    light: 0.0,
};
/// Les densités des DEL sont ajustées : 2,1 V et 3,2 V à la densité de courant d'une puce.
const RED: Semiconductor = Semiconductor {
    name: "DEL ROUGE",
    gap: 1.9,
    saturation: 5.1e-13,
    ideality: 2.0,
    sunlit: 169.3,
    // Cellule GaInP certifiée : 13 mA/cm² sur 16,9.
    collected: 0.77,
    light: 0.3,
};
const BLUE: Semiconductor = Semiconductor {
    name: "DEL BLEUE",
    gap: 2.75,
    saturation: 3e-22,
    ideality: 2.0,
    sunlit: 34.8,
    // Cellule à puits InGaN : rendement quantique de 39 % à 450 nm.
    collected: 0.39,
    light: 0.3,
};

impl Semiconductor {
    /// Matière dopée du catalogue, et vrai si elle est de type P.
    pub fn doped(name: &str) -> Option<(Self, bool)> {
        Some(match name {
            "SILICIUM P" => (SILICON, true),
            "SILICIUM N" => (SILICON, false),
            "SILICIUM P+" => (SILICON, true),
            "SILICIUM N+" => (SILICON, false),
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
        let narrow = self.narrower(other);
        Junction {
            saturation: wide.saturation * area * warm,
            slope: wide.ideality * THERMAL * t,
            photo: narrow.collected * narrow.sunlit * area * sun,
        }
    }

    /// Celle des deux matières dont la bande est la plus étroite : elle absorbe le plus.
    fn narrower<'a>(&'a self, other: &'a Self) -> &'a Self {
        if other.gap < self.gap { other } else { self }
    }

    /// Courant (A/m²) de cette jonction avec `other` sous `irradiance` (W/m²) venue de la DEL
    /// `source`, dont les photons portent sa largeur de bande : rien s'ils sont trop faibles.
    pub fn harvest(&self, other: &Self, irradiance: f64, source: &Self) -> f64 {
        if source.gap < self.gap.max(other.gap) {
            return 0.0;
        }
        // Un photon de `E` eV pour une charge : `I = P / E`, `E` se lisant en volts.
        self.narrower(other).collected * irradiance / source.gap
    }

    /// Courant (A/m²) de cette jonction avec `other` sous `irradiance` (W/m²) rayonnée par un
    /// corps gris à `t` (K) : ses seuls photons plus énergiques que la bande (Planck).
    pub fn glow(&self, other: &Self, irradiance: f64, t: f64) -> f64 {
        let narrow = self.narrower(other);
        let x = narrow.gap / (THERMAL * t);
        // ∫ₓ^∞ u² / (eᵘ − 1) du = Σ e^(−nx) (x²/n + 2x/n² + 2/n³).
        let above: f64 = (1..=20)
            .map(f64::from)
            .map(|n| (-n * x).exp() * (x * x / n + 2.0 * x / (n * n) + 2.0 / (n * n * n)))
            .sum();
        // Photons par joule rayonné : 15 / (π⁴ k T) fois cette intégrale.
        narrow.collected * irradiance * 15.0 * above / (std::f64::consts::PI.powi(4) * THERMAL * t)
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

/// Gain en courant d'un transistor de base [`BASE_REFERENCE`] entre des côtés ordinaires.
pub const GAIN: f64 = 100.0;
/// Épaisseur de base (m) de ce gain, à l'échelle du jeu.
pub const BASE_REFERENCE: f64 = 0.01;
/// Fois que le gain d'un côté fortement dopé (`+`) est plus grand, pris comme émetteur.
pub const HEAVY: f64 = 3.0;

/// Gain quand le côté de matière `side` sert d'émetteur d'une base épaisse de `width` (m).
/// Il varie comme l'inverse de l'épaisseur.
pub fn gain(side: &str, width: f64) -> f64 {
    let heavy = if side.ends_with('+') { HEAVY } else { 1.0 };
    heavy * GAIN * BASE_REFERENCE / width.max(0.1 * BASE_REFERENCE)
}

/// Deux jonctions de part et d'autre d'une base mince : le courant qui entre par l'une la
/// traverse jusqu'à l'autre (Ebers et Moll, forme « transport »).
///
/// `J = I_s (e^(V_f / V_T) − e^(V_r / V_T))` passe du nœud `ends[0]` au nœud `ends[1]` ; `V_f`
/// et `V_r` sont les tensions des jonctions `forward` et `backward`, de saturation `I_s / β`,
/// `β` étant le gain quand ce côté sert d'émetteur. NPN : `ends` est [collecteur, émetteur] ; PNP : [émetteur,
/// collecteur] ; `forward` est la jonction de l'émetteur.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transistor {
    /// Rang de la jonction de l'émetteur et de celle du collecteur parmi les diodes.
    pub forward: usize,
    /// Rang de la jonction du collecteur.
    pub backward: usize,
    /// Nœuds d'où part et où arrive le courant qui traverse la base.
    pub ends: [usize; 2],
    /// `I_s`, en A.
    pub saturation: f64,
    /// Ce courant à la solution, en A.
    pub current: f64,
}

/// Canal d'un transistor à effet de champ : le courant passe d'un bout à l'autre quand la
/// grille, isolée et sans courant, est assez positive (N) ou négative (P) devant la source.
/// Loi quadratique (Shichman et Hodges) : `I = k (V_ov V_ds − V_ds² / 2)`, puis
/// `k V_ov² / 2` au-delà de `V_ds = V_ov = V_gs − V_t`. La source est le bout le plus bas
/// (N) ou le plus haut (P).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Channel {
    /// Nœud de la grille.
    pub gate: usize,
    /// Nœuds des deux bouts ; le courant compte du premier au second.
    pub ends: [usize; 2],
    /// `k = µ C_ox W / L`, en A/V².
    pub strength: f64,
    /// Seuil, en V, positif pour les deux types.
    pub threshold: f64,
    /// Vrai pour un canal P.
    pub p: bool,
    /// Tensions de la grille et du premier bout devant le second, d'où partir, puis trouvées.
    pub volts: [f64; 2],
    /// Courant à la solution, en A.
    pub current: f64,
}

impl Channel {
    /// Courant du premier bout au second, et ses pentes selon les deux tensions.
    pub fn law(&self, [gate, end]: [f64; 2]) -> (f64, [f64; 2]) {
        let sign = if self.p { -1.0 } else { 1.0 };
        let (gate, end) = (sign * gate, sign * end);
        let toward = |vgs: f64, vds: f64| {
            let over = vgs - self.threshold;
            let k = self.strength;
            if over <= 0.0 {
                (0.0, 0.0, 0.0)
            } else if vds < over {
                (k * (over - 0.5 * vds) * vds, k * vds, k * (over - vds))
            } else {
                (0.5 * k * over * over, k * over, 0.0)
            }
        };
        if end >= 0.0 {
            let (current, gm, gds) = toward(gate, end);
            (sign * current, [gm, gds])
        } else {
            // La source est le premier bout.
            let (current, gm, gds) = toward(gate - end, -end);
            (-sign * current, [-gm, gm + gds])
        }
    }
}

/// Potentiels et courants d'un réseau qui contient des jonctions et des transistors, par la
/// méthode de Newton. Les branches des jonctions sont laissées linéarisées à la solution ; le
/// courant qui traverse chaque base est dans `Transistor::current`, et n'est porté par aucune
/// branche.
pub fn solve_junctions(
    nodes: usize,
    branches: &mut [Branch],
    fed: &[f64],
    diodes: &mut [Diode],
    transistors: &mut [Transistor],
    channels: &mut [Channel],
) -> Result<Flow, ElectricError> {
    for _ in 0..TURNS {
        for diode in diodes.iter() {
            let (current, slope) = diode.junction.current(diode.volts);
            let sign = if diode.reversed { -1.0 } else { 1.0 };
            let branch = &mut branches[diode.branch];
            branch.resistance = 1.0 / slope;
            branch.emf = sign * (current - slope * diode.volts) / slope;
        }
        if !(transistors.is_empty() && channels.is_empty()) {
            carry_across(nodes, branches, fed, diodes, transistors, channels)?;
        }
        let flow = solve(nodes, branches, &injected(fed, transistors, channels))?;
        let mut settled = true;
        for diode in diodes.iter_mut() {
            let new = across(diode, branches, &flow);
            if (new - diode.volts).abs() > 1e-7 {
                settled = false;
                diode.volts = diode.junction.limited(new, diode.volts);
            }
        }
        for channel in channels.iter_mut() {
            let [a, b] = channel.ends.map(|end| flow.potentials[end]);
            let new = [flow.potentials[channel.gate] - b, a - b];
            for (old, new) in channel.volts.iter_mut().zip(new) {
                if (new - *old).abs() > 1e-7 {
                    settled = false;
                    // Des pas d'au plus 2 V, la loi changeant de forme en route.
                    *old += (new - *old).clamp(-2.0, 2.0);
                }
            }
        }
        if settled {
            return Ok(flow);
        }
    }
    Err(ElectricError::InvalidInput("jonction sans solution"))
}

/// Tension d'une jonction, du côté P au côté N.
fn across(diode: &Diode, branches: &[Branch], flow: &Flow) -> f64 {
    let [a, b] = branches[diode.branch].ends.map(|end| flow.potentials[end]);
    if diode.reversed { b - a } else { a - b }
}

/// Les courants reçus par les nœuds, ceux des transistors compris.
pub fn injected(fed: &[f64], transistors: &[Transistor], channels: &[Channel]) -> Vec<f64> {
    let mut fed = fed.to_vec();
    let across = (transistors.iter().map(|t| (t.ends, t.current)))
        .chain(channels.iter().map(|c| (c.ends, c.current)));
    for ([from, to], current) in across {
        fed[from] -= current;
        fed[to] += current;
    }
    fed
}

/// Un courant imposé par deux tensions du réseau, linéarisé : `J = j₀ + Σ g (u − u₀)`, `u`
/// étant la tension entre deux nœuds.
struct Driven {
    ends: [usize; 2],
    value: f64,
    /// Nœuds, tension de départ et pente.
    controls: [([usize; 2], f64, f64); 2],
}

/// Les courants des transistors, tous ensemble : chacun déplace les tensions qui commandent
/// les autres. La réponse du réseau à un ampère de chacun donne un petit système linéaire.
fn carry_across(
    nodes: usize,
    branches: &[Branch],
    fed: &[f64],
    diodes: &[Diode],
    transistors: &mut [Transistor],
    channels: &mut [Channel],
) -> Result<(), ElectricError> {
    let junction = |transistor: &Transistor, rank: usize| {
        let diode = &diodes[rank];
        let [a, b] = branches[diode.branch].ends;
        let nodes = if diode.reversed { [b, a] } else { [a, b] };
        let grown = (diode.volts / diode.junction.slope).min(200.0).exp();
        let slope = transistor.saturation * grown / diode.junction.slope;
        (nodes, diode.volts, slope, grown)
    };
    let mut driven = Vec::with_capacity(transistors.len() + channels.len());
    for transistor in transistors.iter() {
        let e = junction(transistor, transistor.forward);
        let c = junction(transistor, transistor.backward);
        driven.push(Driven {
            ends: transistor.ends,
            value: transistor.saturation * (e.3 - c.3),
            controls: [(e.0, e.1, e.2), (c.0, c.1, -c.2)],
        });
    }
    for channel in channels.iter() {
        let [from, to] = channel.ends;
        let (value, slopes) = channel.law(channel.volts);
        driven.push(Driven {
            ends: channel.ends,
            value,
            controls: [
                ([channel.gate, to], channel.volts[0], slopes[0]),
                ([from, to], channel.volts[1], slopes[1]),
            ],
        });
    }
    let still = solve(nodes, branches, fed)?;
    let dead: Vec<Branch> = (branches.iter())
        .map(|branch| Branch {
            emf: 0.0,
            ..*branch
        })
        .collect();
    let mut answers = Vec::with_capacity(driven.len());
    for source in &driven {
        let mut one = vec![0.0; nodes];
        let [from, to] = source.ends;
        (one[from], one[to]) = (-1.0, 1.0);
        answers.push(solve(nodes, &dead, &one)?);
    }
    let count = driven.len();
    let mut rows = Vec::with_capacity(count);
    for (i, source) in driven.iter().enumerate() {
        let mut row = vec![0.0; count + 1];
        row[i] = 1.0;
        row[count] = source.value;
        for &([a, b], from, slope) in &source.controls {
            let change = |flow: &Flow| flow.potentials[a] - flow.potentials[b];
            for (j, answer) in answers.iter().enumerate() {
                row[j] -= slope * change(answer);
            }
            row[count] += slope * (change(&still) - from);
        }
        rows.push(row);
    }
    let mut found = eliminate(rows)?.into_iter();
    let currents = (transistors.iter_mut().map(|t| &mut t.current))
        .chain(channels.iter_mut().map(|c| &mut c.current));
    for current in currents {
        *current = found.next().unwrap_or(0.0);
    }
    Ok(())
}

/// Système linéaire plein, par élimination de Gauss avec pivot partiel.
fn eliminate(mut rows: Vec<Vec<f64>>) -> Result<Vec<f64>, ElectricError> {
    let count = rows.len();
    for i in 0..count {
        let best = (i..count)
            .max_by(|&a, &b| rows[a][i].abs().total_cmp(&rows[b][i].abs()))
            .unwrap_or(i);
        rows.swap(i, best);
        if !(rows[i][i].is_finite() && rows[i][i] != 0.0) {
            return Err(ElectricError::InvalidInput("transistors sans solution"));
        }
        let pivot = rows[i].clone();
        for row in &mut rows[i + 1..] {
            let share = row[i] / pivot[i];
            for (x, y) in row.iter_mut().zip(&pivot).skip(i) {
                *x -= share * y;
            }
        }
    }
    let mut found = vec![0.0; count];
    for i in (0..count).rev() {
        let known: f64 = (i + 1..count).map(|j| rows[i][j] * found[j]).sum();
        found[i] = (rows[i][count] - known) / rows[i][i];
    }
    Ok(found)
}
