//! Méthode de Joback : propriétés d'un composé organique d'après ses groupes d'atomes.
//! K. G. Joback et R. C. Reid, *Chem. Eng. Commun.* 57, 233 (1987). Article non relu ;
//! coefficients et formules repris de la bibliothèque `thermo` de C. Bell (licence MIT,
//! `thermo/group_contribution/joback.py`), lue le 31 décembre 2026. Erreurs moyennes
//! annoncées : environ 13 K sur l'ébullition, 23 K sur la fusion.

use crate::Molecule;

/// Contributions : ébullition et fusion (K), enthalpie de formation gazeuse, de fusion et
/// de vaporisation (kJ/mol).
#[rustfmt::skip]
const GROUPS: [[f64; 5]; 41] = [
    [23.58, -5.1, -76.45, 0.908, 2.373],
    [22.88, 11.27, -20.64, 2.59, 2.226],
    [21.74, 12.64, 29.89, 0.749, 1.691],
    [18.25, 46.43, 82.23, -1.46, 0.636],
    [18.18, -4.32, -9.63, -0.473, 1.724],
    [24.96, 8.73, 37.97, 2.691, 2.205],
    [24.14, 11.14, 83.99, 3.063, 2.138],
    [26.15, 17.78, 142.14, 4.72, 2.661],
    [9.2, -11.18, 79.3, 2.322, 1.155],
    [27.38, 64.32, 115.51, 4.151, 3.302],
    [27.15, 7.75, -26.8, 0.49, 2.398],
    [21.78, 19.88, 8.67, 3.243, 1.942],
    [21.32, 60.15, 79.72, -1.373, 0.644],
    [26.73, 8.13, 2.09, 1.101, 2.544],
    [31.01, 37.02, 46.43, 2.394, 3.059],
    [-0.03, -15.78, -251.92, 1.398, -0.67],
    [38.13, 13.55, -71.55, 2.515, 4.532],
    [66.86, 43.43, -29.48, 3.603, 6.582],
    [93.84, 41.69, 21.06, 2.724, 9.52],
    [92.88, 44.45, -208.04, 2.406, 16.826],
    [76.34, 82.83, -221.65, 4.49, 12.499],
    [22.42, 22.23, -132.22, 1.188, 2.41],
    [31.22, 23.05, -138.16, 5.879, 4.682],
    [76.75, 61.2, -133.22, 4.189, 8.972],
    [94.97, 75.97, -164.5, 0.0, 6.645],
    [72.24, 36.9, -162.03, 3.197, 9.093],
    [169.09, 155.5, -426.72, 11.051, 19.537],
    [81.1, 53.6, -337.92, 6.959, 9.633],
    [-10.5, 2.08, -247.61, 3.624, 5.909],
    [73.23, 66.89, -22.02, 3.515, 10.788],
    [50.17, 52.66, 53.47, 5.099, 6.436],
    [52.82, 101.51, 31.65, 7.49, 6.93],
    [11.74, 48.84, 123.34, 4.703, 1.896],
    // La fusion manque pour ce groupe : 0.
    [74.6, 0.0, 23.61, 0.0, 3.335],
    [57.55, 68.4, 55.52, 3.649, 6.528],
    [83.08, 68.91, 93.7, 0.0, 12.169],
    [125.66, 59.89, 88.43, 2.414, 12.851],
    [152.54, 127.24, -66.57, 9.679, 16.738],
    [63.56, 20.09, -17.33, 2.36, 6.884],
    [68.78, 34.4, 41.87, 4.13, 6.817],
    [52.1, 79.93, 39.1, 1.557, 5.984],
];

/// Ce que la méthode donne.
pub(crate) struct Estimate {
    /// K.
    pub melting: f64,
    /// K.
    pub boiling: f64,
    /// Gaz à 298 K, J/mol.
    pub formation: f64,
    /// J/mol.
    pub fusion: f64,
    /// J/mol.
    pub vaporization: f64,
}

/// Rien si un atome n'entre dans aucun groupe, ou si la molécule n'est pas organique.
pub(crate) fn estimate(molecule: &Molecule) -> Option<Estimate> {
    let groups = split(molecule)?;
    let sum = |column: usize| groups.iter().map(|&g| GROUPS[g - 1][column]).sum::<f64>();
    Some(Estimate {
        boiling: 198.2 + sum(0),
        melting: 122.5 + sum(1),
        formation: 1e3 * (68.29 + sum(2)),
        fusion: 1e3 * (-0.88 + sum(3)).max(0.5),
        vaporization: 1e3 * (15.3 + sum(4)),
    })
}

/// Les numéros de groupe (1 à 41) qui couvrent la molécule.
fn split(molecule: &Molecule) -> Option<Vec<usize>> {
    let atoms = molecule.atoms();
    let symbol = |i: usize| atoms[i].element.symbol;
    let near = |i: usize| molecule.neighbours(i).collect::<Vec<_>>();
    let heavy: Vec<usize> = (0..atoms.len()).filter(|&i| symbol(i) != "H").collect();
    if molecule.fragments().len() != 1 || !heavy.iter().any(|&i| symbol(i) == "C") {
        return None;
    }
    let hydrogens = |i: usize| near(i).iter().filter(|n| symbol(n.0) == "H").count();
    let ring = |i: usize| near(i).iter().any(|n| molecule.in_ring(i, n.0));
    let mut used = vec![false; atoms.len()];
    let mut groups = Vec::new();
    // Les groupes à plusieurs atomes d'abord.
    for &i in &heavy {
        let around = near(i);
        let find = |wanted: &str, order: u32| {
            (around.iter())
                .find(|n| symbol(n.0) == wanted && n.1 == order)
                .map(|n| n.0)
        };
        if symbol(i) == "N" && atoms[i].charge == 1 {
            let (double, single) = (find("O", 2)?, find("O", 1)?);
            (used[i], used[double], used[single]) = (true, true, true);
            groups.push(38);
        } else if symbol(i) == "C" {
            if let Some(nitrogen) = find("N", 3) {
                (used[i], used[nitrogen]) = (true, true);
                groups.push(37);
                continue;
            }
            let Some(double) = find("O", 2) else {
                continue;
            };
            let single = find("O", 1);
            (used[i], used[double]) = (true, true);
            match single {
                Some(o) if hydrogens(o) == 1 => {
                    used[o] = true;
                    groups.push(27);
                }
                Some(o) if hydrogens(i) == 0 => {
                    used[o] = true;
                    groups.push(28);
                }
                _ if hydrogens(i) == 1 => groups.push(26),
                _ => groups.push(if ring(i) { 25 } else { 24 }),
            }
        }
    }
    for &i in &heavy {
        if used[i] {
            continue;
        }
        if atoms[i].charge != 0 {
            return None;
        }
        let around = near(i);
        let h = hydrogens(i);
        let doubles = around.iter().filter(|n| n.1 == 2).count();
        let triples = around.iter().filter(|n| n.1 == 3).count();
        let cyclic = ring(i);
        let aromatic = cyclic && doubles > 0;
        let pick = |acyclic: usize, cycle: usize| if cyclic { cycle } else { acyclic };
        let group = match symbol(i) {
            "C" if triples == 1 => match h {
                1 => 9,
                0 => 10,
                _ => return None,
            },
            "C" if doubles == 2 => 8,
            "C" if doubles == 1 => match h {
                2 => 5,
                1 => pick(6, 14),
                0 => pick(7, 15),
                _ => return None,
            },
            "C" => match h {
                3 => 1,
                2 => pick(2, 11),
                1 => pick(3, 12),
                0 => pick(4, 13),
                _ => return None,
            },
            "F" => 16,
            "Cl" => 17,
            "Br" => 18,
            "I" => 19,
            "O" if h == 1 => {
                let on_ring = around
                    .iter()
                    .any(|&(n, _)| symbol(n) == "C" && ring(n) && near(n).iter().any(|m| m.1 == 2));
                if on_ring { 21 } else { 20 }
            }
            "O" if h == 0 && around.len() == 2 => pick(22, 23),
            "O" if doubles == 1 => 29,
            "N" if triples == 0 => match (h, doubles) {
                (2, 0) => 30,
                (1, 0) => pick(31, 32),
                (0, 0) if around.len() == 3 => 33,
                (1, 1) => 36,
                (0, 1) => {
                    if aromatic {
                        35
                    } else {
                        34
                    }
                }
                _ => return None,
            },
            "S" if h == 1 => 39,
            "S" if h == 0 && doubles == 0 => pick(40, 41),
            _ => return None,
        };
        used[i] = true;
        groups.push(group);
    }
    Some(groups)
}
