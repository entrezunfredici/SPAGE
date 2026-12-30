//! Rayonnement diffusé : des photons tirés au hasard depuis une source ponctuelle
//! isotrope dans un milieu infini, pour mesurer le **facteur d'accumulation**
//! `B = dose totale / dose des photons jamais déviés`.
//!
//! Diffusion Compton (Klein-Nishina, tirage de Kahn), création de paires (deux
//! photons de 511 keV), le reste absorbé. Ni fluorescence, ni rayonnement de
//! freinage, ni diffusion cohérente.

use crate::shield::Matter;

/// Énergie de repos de l'électron, keV.
const REST: f64 = 510.998_95;
/// Rayon classique de l'électron, cm.
const RADIUS: f64 = 2.817_940_32e-13;

/// Suite pseudo-aléatoire (SplitMix64) : mêmes tirages d'un essai à l'autre.
pub(crate) struct Random(pub u64);

impl Random {
    pub fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }
}

/// Section efficace Compton totale par électron (Klein-Nishina), cm².
fn klein_nishina(energy: f64) -> f64 {
    let k = energy / REST;
    let l = (1.0 + 2.0 * k).ln();
    let first = (1.0 + k) / (k * k) * (2.0 * (1.0 + k) / (1.0 + 2.0 * k) - l / k);
    let second = l / (2.0 * k) - (1.0 + 3.0 * k) / (1.0 + 2.0 * k).powi(2);
    2.0 * std::f64::consts::PI * RADIUS * RADIUS * (first + second)
}

/// Tirage de Kahn : énergie après le choc et cosinus de la déviation.
fn compton(energy: f64, random: &mut Random) -> (f64, f64) {
    let k = energy / REST;
    loop {
        let (a, b, c) = (random.next(), random.next(), random.next());
        // `x` = énergie avant / énergie après.
        let x = if a <= (1.0 + 2.0 * k) / (9.0 + 2.0 * k) {
            let x = 1.0 + 2.0 * k * b;
            if c > 4.0 * (1.0 / x - 1.0 / (x * x)) {
                continue;
            }
            x
        } else {
            let x = (1.0 + 2.0 * k) / (1.0 + 2.0 * k * b);
            let cosine = 1.0 - (x - 1.0) / k;
            if c > 0.5 * (cosine * cosine + 1.0 / x) {
                continue;
            }
            x
        };
        return (energy / x, 1.0 - (x - 1.0) / k);
    }
}

/// Électrons par gramme : `N_A Z / A`.
pub(crate) fn electrons_per_gram(matter: Matter) -> f64 {
    let ratio = match matter {
        Matter::Water => 0.5551,
        Matter::Air => 0.4992,
        Matter::Concrete => 0.50,
        Matter::Borosilicate => 0.497,
        Matter::Element(z) => {
            // Masses atomiques des éléments courants des écrans ; sinon `Z/A`
            // interpolé entre eux.
            const KNOWN: [(f64, f64); 9] = [
                (1.0, 0.992),
                (6.0, 0.4995),
                (13.0, 0.4818),
                (26.0, 0.4656),
                (29.0, 0.4564),
                (50.0, 0.4212),
                (74.0, 0.4025),
                (82.0, 0.3958),
                (92.0, 0.3865),
            ];
            let z = f64::from(z.clamp(1, 92));
            let next = KNOWN.partition_point(|row| row.0 < z).clamp(1, 8);
            let (low, high) = (KNOWN[next - 1], KNOWN[next]);
            low.1 + (high.1 - low.1) * (z - low.0) / (high.0 - low.0)
        }
    };
    6.022_140_76e23 * ratio
}

/// Facteur d'accumulation en kerma dans l'air d'une source de `energy` keV dans un
/// milieu infini, aux profondeurs `depths` (en libres parcours moyens, croissantes),
/// avec `histories` photons.
pub fn buildup(matter: Matter, energy: f64, depths: &[f64], histories: u32, seed: u64) -> Vec<f64> {
    let electrons = electrons_per_gram(matter);
    let mu = |e: f64| matter.attenuation(e).0 * 10.0;
    let kerma = |e: f64| e * Matter::Air.attenuation(e).1;
    let unit = 1.0 / mu(energy);
    let radii: Vec<f64> = depths.iter().map(|d| d * unit).collect();
    let far = radii.last().copied().unwrap_or(0.0) + 6.0 * unit;
    let mut scored = vec![0.0; radii.len()];
    let mut random = Random(seed);
    for _ in 0..histories {
        // Photons en attente : position (cm, par g/cm³), direction, énergie, poids, dévié.
        let start = isotropic(&mut random);
        let mut waiting = vec![([0.0; 3], start, energy, 1.0, false)];
        while let Some((mut at, mut way, mut e, mut weight, mut scattered)) = waiting.pop() {
            loop {
                let total = mu(e);
                let path = -(1.0 - random.next()).ln() / total;
                // Franchissements des sphères de mesure, des photons déviés seulement :
                // les autres se calculent exactement.
                if scattered {
                    let along = dot(at, way);
                    for (radius, score) in radii.iter().zip(&mut scored) {
                        let root = along * along - (dot(at, at) - radius * radius);
                        if root <= 0.0 {
                            continue;
                        }
                        let root = root.sqrt();
                        for t in [-along - root, -along + root] {
                            if t > 0.0 && t <= path {
                                // Cosinus avec la normale, borné pour les rasants.
                                let cosine = (root / radius).max(0.05);
                                *score += weight * kerma(e) / cosine;
                            }
                        }
                    }
                }
                at = std::array::from_fn(|i| at[i] + path * way[i]);
                if dot(at, at) > far * far {
                    break;
                }
                let scattering = (klein_nishina(e) * electrons).min(total);
                let pairs = if e > 2.0 * REST {
                    total - scattering
                } else {
                    0.0
                };
                let choice = random.next() * total;
                if choice < pairs {
                    for _ in 0..2 {
                        waiting.push((at, isotropic(&mut random), REST, weight, true));
                    }
                    break;
                }
                if choice >= pairs + scattering {
                    break;
                }
                let (after, cosine) = compton(e, &mut random);
                way = turn(way, cosine, random.next());
                e = after;
                scattered = true;
                if e < 15.0 {
                    break;
                }
                // Roulette russe des photons devenus très mous.
                if e < 0.05 * energy && e < 100.0 {
                    if random.next() < 0.5 {
                        break;
                    }
                    weight *= 2.0;
                }
            }
        }
    }
    depths
        .iter()
        .zip(&scored)
        .map(|(depth, score)| {
            let direct = kerma(energy) * (-depth).exp();
            1.0 + score / f64::from(histories) / direct
        })
        .collect()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn isotropic(random: &mut Random) -> [f64; 3] {
    let z = 2.0 * random.next() - 1.0;
    let angle = std::f64::consts::TAU * random.next();
    let flat = (1.0 - z * z).sqrt();
    [flat * angle.cos(), flat * angle.sin(), z]
}

/// Dévie `way` d'un angle de cosinus donné, autour d'un azimut tiré au hasard.
fn turn(way: [f64; 3], cosine: f64, azimuth: f64) -> [f64; 3] {
    let sine = (1.0 - cosine * cosine).max(0.0).sqrt();
    let (s, c) = (std::f64::consts::TAU * azimuth).sin_cos();
    let [u, v, w] = way;
    let flat = (1.0 - w * w).sqrt();
    if flat < 1e-6 {
        return [sine * c, sine * s, cosine * w.signum()];
    }
    [
        cosine * u + sine * (u * w * c - v * s) / flat,
        cosine * v + sine * (v * w * c + u * s) / flat,
        cosine * w - sine * flat * c,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compton_keeps_the_kinematics() {
        let mut random = Random(1);
        for energy in [50.0, 662.0, 3000.0] {
            for _ in 0..2000 {
                let (after, cosine) = compton(energy, &mut random);
                let expected = energy / (1.0 + energy / REST * (1.0 - cosine));
                assert!((after / expected - 1.0).abs() < 1e-9);
                assert!((-1.0..=1.0).contains(&cosine));
            }
        }
        // Limite de Thomson : 0,665 barn.
        assert!((klein_nishina(0.1) / 0.6652e-24 - 1.0).abs() < 1e-2);
    }

    /// Ordres de grandeur des tables ANSI/ANS-6.4.3, **rappelés de mémoire** :
    /// eau à 1 MeV, environ 2,1 à 1 libre parcours et 7 à 4 ; plomb, 1,4 et 2,3.
    #[test]
    fn buildup_has_the_usual_size() {
        let water = buildup(Matter::Water, 1000.0, &[1.0, 4.0], 40_000, 3);
        let lead = buildup(Matter::Element(82), 1000.0, &[1.0, 4.0], 40_000, 3);
        println!("eau {water:?} plomb {lead:?}");
        assert!((1.7..2.6).contains(&water[0]), "{water:?}");
        assert!((5.5..9.5).contains(&water[1]), "{water:?}");
        assert!((1.2..1.6).contains(&lead[0]), "{lead:?}");
        assert!((1.8..2.9).contains(&lead[1]), "{lead:?}");
    }

    /// Écrit la table de `buildup.rs` : `cargo test --release -p physics-radioactivity
    /// write_buildup -- --ignored`.
    #[test]
    #[ignore = "écrit la table des facteurs d'accumulation"]
    fn write_buildup() {
        const ENERGIES: [f64; 10] = [
            60.0, 100.0, 200.0, 400.0, 662.0, 1000.0, 1500.0, 2500.0, 4000.0, 8000.0,
        ];
        const DEPTHS: [f64; 6] = [0.5, 1.0, 2.0, 4.0, 7.0, 10.0];
        let matters = [
            ("Matter::Water", Matter::Water),
            ("Matter::Concrete", Matter::Concrete),
            ("Matter::Element(13)", Matter::Element(13)),
            ("Matter::Element(26)", Matter::Element(26)),
            ("Matter::Element(50)", Matter::Element(50)),
            ("Matter::Element(74)", Matter::Element(74)),
            ("Matter::Element(82)", Matter::Element(82)),
            ("Matter::Element(92)", Matter::Element(92)),
        ];
        let mut text = String::from(
            "//! Table **écrite par** `transport::tests::write_buildup` (tirages au hasard,\n\
             //! graine fixe) : facteurs d'accumulation en kerma dans l'air, source\n\
             //! ponctuelle en milieu infini.\n\n\
             use crate::shield::Matter;\n\n",
        );
        text += &format!("pub(crate) const ENERGIES: [f64; 10] = {ENERGIES:?};\n");
        text += &format!("pub(crate) const DEPTHS: [f64; 6] = {DEPTHS:?};\n\n");
        text += "// Des valeurs de la table tombent près de π.\n#[allow(clippy::approx_constant)]\n#[rustfmt::skip]\npub(crate) const TABLE: &[(Matter, [[f64; 6]; 10])] = &[\n";
        for (name, matter) in matters {
            text += &format!("    ({name}, [\n");
            for (rank, energy) in ENERGIES.iter().enumerate() {
                let found = buildup(matter, *energy, &DEPTHS, 150_000, 7 + rank as u64);
                let row: Vec<String> = found.iter().map(|b| format!("{b:.3}")).collect();
                text += &format!("        [{}],\n", row.join(", "));
            }
            text += "    ]),\n";
        }
        text += "];\n";
        std::fs::write(concat!(env!("CARGO_MANIFEST_DIR"), "/src/buildup.rs"), text).unwrap();
    }
}
