//! Ce qu'un métal oppose au courant : sa résistivité, et l'étranglement d'un contact.

use crate::ElectricError;

/// Constante de Lorenz, `π² k² / (3 e²)`, en V²/K² : un métal conduit la chaleur comme il
/// conduit le courant (loi de Wiedemann et Franz).
const LORENZ: f64 = 2.443e-8;
/// 1 µΩ·cm, soit 10⁻⁸ Ω·m, l'unité des tables.
const UNIT: f64 = 1e-8;

/// Arc du cuivre (13,1 V mesurés), pris aussi pour les métaux sans mesure.
const ARC: [f64; 2] = [13.0, 0.4];

/// Un métal, vu par le courant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conductor {
    /// Températures (K) croissantes et résistivités, en 10⁻⁸ Ω·m.
    table: &'static [[f64; 2]],
    /// Ajout constant des impuretés, dans la même unité (règle de Matthiessen).
    added: f64,
    /// Température de fusion (K) et chaleur qu'elle prend (J/kg).
    melting: [f64; 2],
    /// Tension (V) et courant (A) les plus faibles d'un arc.
    arc: [f64; 2],
    estimated: bool,
}

/// Fer pur (CINDAS, rapport 60), non corrigé de la dilatation, comme les autres tables.
const IRON: &[[f64; 2]] = &[
    [293.0, 9.61],
    [400.0, 16.08],
    [500.0, 23.66],
    [600.0, 32.92],
    [700.0, 44.02],
    [800.0, 57.14],
    [900.0, 72.46],
    [1000.0, 90.80],
    [1043.0, 101.1],
    [1200.0, 111.5],
    [1400.0, 117.9],
    [1600.0, 123.0],
    [1811.0, 128.6],
];

impl Conductor {
    /// Métal du catalogue de matériaux, par son nom ; aucun s'il n'a pas de mesure ici.
    ///
    /// Températures et chaleurs de fusion des corps purs : tables du CRC. Celles des alliages
    /// tombent dans les plages publiées. Chaleurs de fusion du laiton, de
    /// la fonte et du titane : tables d'ingénieur ; inox 304, bronze à l'étain, 6061 et 2014 :
    /// MakeItFrom.
    pub fn measured(name: &str) -> Option<Self> {
        let (table, added, melting): (&'static [[f64; 2]], f64, [f64; 2]) = match name {
            // Matula, 1979.
            "CUIVRE" => (
                &[
                    [293.0, 1.678],
                    [400.0, 2.402],
                    [600.0, 3.792],
                    [800.0, 5.262],
                    [1000.0, 6.858],
                    [1200.0, 8.626],
                    [1357.6, 10.171],
                ],
                0.0,
                [1357.8, 205e3],
            ),
            "ARGENT" => (
                &[
                    [293.0, 1.587],
                    [400.0, 2.241],
                    [600.0, 3.531],
                    [800.0, 4.912],
                    [1000.0, 6.396],
                    [1235.1, 8.415],
                ],
                0.0,
                [1234.9, 105e3],
            ),
            // Semi-conducteurs dopés, `1 / (q N µ)` pour N = 10¹⁶ cm⁻³ ; µ diminue comme T^-2,3,
            // puis les porteurs créés par la chaleur prennent le dessus.
            "SILICIUM P" => (
                &[
                    [293.0, 1.34e6],
                    [400.0, 2.75e6],
                    [500.0, 4.6e6],
                    [800.0, 7e4],
                    [1687.0, 6e3],
                ],
                0.0,
                [1687.0, 1787e3],
            ),
            "SILICIUM N" => (
                &[
                    [293.0, 4.9e5],
                    [400.0, 1.0e6],
                    [500.0, 1.7e6],
                    [800.0, 7e4],
                    [1687.0, 6e3],
                ],
                0.0,
                [1687.0, 1787e3],
            ),
            // Dopés à 10¹⁸ cm⁻³ : bien plus conducteurs.
            "SILICIUM P+" => (&[[293.0, 5e4], [1687.0, 6e3]], 0.0, [1687.0, 1787e3]),
            "SILICIUM N+" => (&[[293.0, 2e4], [1687.0, 6e3]], 0.0, [1687.0, 1787e3]),
            // Carbone aggloméré : 0,1 Ω·m, pris constant.
            "CARBONE" => (&[[293.0, 1e7]], 0.0, [3900.0, 1e6]),
            "ALINGAP P" => (&[[293.0, 5e5]], 0.0, [1700.0, 700e3]),
            "ALINGAP N" => (&[[293.0, 1e5]], 0.0, [1700.0, 700e3]),
            "INGAN P" => (&[[293.0, 1e6]], 0.0, [2000.0, 700e3]),
            "INGAN N" => (&[[293.0, 5e3]], 0.0, [2000.0, 700e3]),
            // Desai et al., 1984.
            "ALUMINIUM" => (
                &[
                    [293.0, 2.650],
                    [400.0, 3.866],
                    [500.0, 4.995],
                    [700.0, 7.350],
                    [800.0, 8.700],
                    [900.0, 10.18],
                    [933.5, 10.74],
                ],
                0.0,
                [933.5, 397e3],
            ),
            "TUNGSTENE" => (
                &[
                    [293.0, 5.28],
                    [400.0, 7.83],
                    [600.0, 12.98],
                    [1000.0, 24.43],
                    [1500.0, 40.09],
                    [2000.0, 56.83],
                    [2400.0, 70.81],
                    [2800.0, 85.26],
                    [3200.0, 100.2],
                    [3660.0, 118.0],
                ],
                0.0,
                [3695.0, 285e3],
            ),
            "ZINC" => (
                &[
                    [293.0, 5.964],
                    [550.0, 12.54],
                    [600.0, 13.91],
                    [692.7, 16.53],
                ],
                0.0,
                [692.7, 112e3],
            ),
            // CINDAS, rapport 60.
            "NICKEL" => (
                &[
                    [293.0, 6.93],
                    [400.0, 11.78],
                    [500.0, 17.67],
                    [600.0, 25.54],
                    [630.0, 28.71],
                    [700.0, 32.14],
                    [1000.0, 41.41],
                    [1400.0, 51.73],
                    [1728.0, 60.22],
                ],
                0.0,
                [1728.0, 298e3],
            ),
            "FER" => (IRON, 0.0, [1811.0, 247e3]),
            // 14,3e-8 à 20 °C : un acier peu allié, dont le carbone ajoute toujours autant.
            "ACIER" | "ACIER CR-MO" => (IRON, 4.7, [1780.0, 247e3]),
            // AISI 304 (CINDAS, 1977).
            "ACIER INOX" => (
                &[
                    [293.0, 71.3],
                    [400.0, 79.8],
                    [500.0, 86.8],
                    [600.0, 93.3],
                    [800.0, 104.3],
                    [1000.0, 112.5],
                    [1200.0, 118.7],
                    [1400.0, 124.0],
                    [1672.0, 130.4],
                ],
                0.0,
                [1672.0, 290e3],
            ),
            // Deux températures du CRC Handbook, prolongées en droite.
            "OR" => (&[[293.0, 2.214], [500.0, 3.97]], 0.0, [1337.3, 64e3]),
            "PLOMB" => (&[[293.0, 20.8], [500.0, 38.3]], 0.0, [600.6, 23e3]),
            "MAGNESIUM" => (&[[293.0, 4.39], [500.0, 7.86]], 0.0, [923.0, 349e3]),
            "PLATINE" => (&[[293.0, 10.5], [500.0, 18.3]], 0.0, [2041.0, 113e3]),
            "MOLYBDENE" => (&[[293.0, 5.34], [500.0, 10.6]], 0.0, [2896.0, 390e3]),
            "CHROME" => (&[[293.0, 12.5], [500.0, 20.1]], 0.0, [2180.0, 404e3]),
            "LITHIUM" => (&[[273.0, 8.53], [300.0, 9.55]], 0.0, [453.7, 432e3]),
            "SODIUM" => (&[[273.0, 4.33], [300.0, 4.93]], 0.0, [370.9, 113e3]),
            // Valeur à 20 °C et coefficient usuels : 4,2e-3, 1,5e-3 par kelvin.
            "ETAIN" => (&[[293.0, 11.5], [493.0, 21.2]], 0.0, [505.1, 60e3]),
            "LAITON" => (&[[293.0, 6.2], [693.0, 9.92]], 0.0, [1200.0, 168e3]),
            // Une seule valeur, tenue constante.
            "FONTE" => (&[[293.0, 100.0]], 0.0, [1420.0, 126e3]),
            "BRONZE" => (&[[293.0, 14.4]], 0.0, [1200.0, 190e3]),
            // Bronze fritté, un quart de pores : 14,4 / 0,75^1,5 (Bruggeman), estimé.
            "BRONZE HUILE" => (&[[293.0, 22.2]], 0.0, [1200.0, 190e3]),
            "ALU 6061" => (&[[293.0, 3.7]], 0.0, [855.0, 400e3]),
            "ALU 2014" => (&[[293.0, 3.4]], 0.0, [780.0, 400e3]),
            // Aimants frittés : milieu de 110 à 170, sans mesure à chaud. La ferrite isole.
            "AIMANT NEODYME" => (&[[293.0, 140.0]], 0.0, [1450.0, 250e3]),
            "TITANE" => (&[[293.0, 42.0]], 0.0, [1941.0, 390e3]),
            _ => return None,
        };
        // Arcs : cuivre mesuré ; argent, or et platine : manuel Ney ; nickel : table de Holm ; fer,
        // tungstène, zinc et molybdène : d'après Holm, de mémoire.
        let arc = match name {
            "ARGENT" => [12.0, 0.4],
            "OR" => [15.0, 0.38],
            "FER" | "ACIER" | "ACIER CR-MO" | "ACIER INOX" | "FONTE" => [14.0, 0.45],
            "NICKEL" => [14.0, 0.5],
            "TUNGSTENE" => [15.0, 1.0],
            "ZINC" => [10.5, 0.1],
            "PLATINE" => [17.5, 0.9],
            "MOLYBDENE" => [17.0, 0.75],
            _ => ARC,
        };
        Some(Self {
            table,
            added,
            melting,
            arc,
            estimated: false,
        })
    }

    /// Un métal sans mesure : 50·10⁻⁸ Ω·m, au milieu des métaux peu conducteurs, et une
    /// fusion vers 1 500 K. Un ordre de grandeur.
    pub fn unknown_metal() -> Self {
        Self {
            table: &[[293.0, 50.0]],
            added: 0.0,
            melting: [1500.0, 200e3],
            arc: ARC,
            estimated: true,
        }
    }

    /// Vrai si rien n'est mesuré.
    pub fn estimated(&self) -> bool {
        self.estimated
    }

    /// Résistivité (Ω·m) à `t` (K) : droites entre les mesures, prolongées au-delà.
    pub fn resistivity(&self, t: f64) -> f64 {
        let value = match self.table {
            [] => 0.0,
            [only] => only[1],
            table => {
                let k = (table[1..table.len() - 1].iter())
                    .filter(|point| t > point[0])
                    .count();
                let [low, high] = [table[k], table[k + 1]];
                low[1] + (high[1] - low[1]) * (t - low[0]) / (high[0] - low[0])
            }
        };
        // La droite prolongée vers le froid finirait par s'annuler.
        UNIT * (value + self.added).max(0.05 * self.table[0][1])
    }

    /// Résistance (Ω) d'une barre de longueur `length` (m) et de section `area` (m²).
    pub fn resistance(&self, t: f64, length: f64, area: f64) -> f64 {
        self.resistivity(t) * length / area
    }

    /// Température de fusion, en K.
    pub fn melting_point(&self) -> f64 {
        self.melting[0]
    }

    /// Tension (V) et courant (A) sous lesquels un arc ne tient pas.
    pub fn arc(&self) -> [f64; 2] {
        self.arc
    }

    /// Chaleur de fusion, en J/kg.
    pub fn melting_heat(&self) -> f64 {
        self.melting[1]
    }
}

/// Résistance (Ω) d'un contact entre deux métaux de résistivités `resistivities` (Ω·m),
/// pressés par `force` (N) sur une face d'aire `area` (m²).
///
/// Deux surfaces ne se touchent que par quelques bosses, écrasées jusqu'à porter la force :
/// une tache de rayon `a = √(F / (π H))`, `hardness` étant la dureté `H` (Pa) du plus tendre.
/// Le courant s'y étrangle : `R = (ρ₁ + ρ₂) / (4 a)` (Holm). Surfaces propres, une seule tache.
pub fn constriction(
    resistivities: [f64; 2],
    force: f64,
    hardness: f64,
    area: f64,
) -> Result<f64, ElectricError> {
    let values = [resistivities[0], resistivities[1], force, hardness, area];
    if values.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
        return Err(ElectricError::InvalidInput(
            "contact de grandeurs strictement positives",
        ));
    }
    let radius = (force / hardness).min(area) / std::f64::consts::PI;
    Ok((resistivities[0] + resistivities[1]) / (4.0 * radius.sqrt()))
}

/// Chaleur (W/K) qui passe par une résistance `resistance` (Ω) de métal à `t` (K), par kelvin
/// d'écart : `L T / R`. Le courant et la chaleur suivent le même chemin (Wiedemann et Franz).
pub fn heat_conductance(resistance: f64, t: f64) -> f64 {
    LORENZ * t / resistance
}

/// Tension (V) qui porte la tache d'un contact à `hottest` (K) entre des métaux à `t` (K) :
/// `U² = 4 L (T² − T₀²)`, `L` étant la constante de Lorenz (Kohlrausch).
///
/// À la fusion, la tache s'élargit et se soude : la tension d'un contact ne la dépasse guère.
pub fn contact_voltage(hottest: f64, t: f64) -> f64 {
    2.0 * (LORENZ * (hottest * hottest - t * t).max(0.0)).sqrt()
}
