//! Le corps humain dans un circuit : ce qu'il laisse passer, et ce que ça lui fait.

/// Tension (V) et résistance (Ω) d'une main à l'autre, peau sèche, valeur médiane (CEI 60479).
const HANDS: [[f64; 2]; 4] = [
    [25.0, 3250.0],
    [100.0, 1875.0],
    [220.0, 1350.0],
    [1000.0, 1050.0],
];
/// Résistance (Ω) une fois la peau mouillée (NIOSH).
const WET: f64 = 1000.0;

/// Effet d'un courant continu.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Shock {
    /// Rien de senti.
    Nothing,
    /// Picotement.
    Felt,
    /// Muscles contractés, brûlures.
    Painful,
    /// Le cœur peut s'arrêter.
    Deadly,
}

/// Résistance (Ω) du corps sous `volts` (V) : la peau cède quand la tension monte.
pub fn body_resistance(volts: f64, wet: bool) -> f64 {
    let volts = volts.abs();
    let k = (HANDS[1..3].iter())
        .filter(|point| volts > point[0])
        .count();
    let [low, high] = [HANDS[k], HANDS[k + 1]];
    let share = ((volts - low[0]) / (high[0] - low[0])).clamp(0.0, 1.0);
    let dry = low[1] + share * (high[1] - low[1]);
    if wet { dry.min(WET) } else { dry }
}

/// Effet d'un courant continu de `current` (A). Le premier seuil est celui des plus sensibles
/// (2,1 à 12,6 mA selon les personnes, NASA), le dernier celui où le cœur fibrille en courant continu
/// (90 à 130 mA) ; 30 mA est le seuil des disjoncteurs différentiels.
pub fn shock(current: f64) -> Shock {
    match current.abs() {
        i if i >= 0.09 => Shock::Deadly,
        i if i >= 0.03 => Shock::Painful,
        i if i >= 2e-3 => Shock::Felt,
        _ => Shock::Nothing,
    }
}
