//! Vibrations propres d'un solide élastique libre, par la méthode de Rayleigh-Ritz sur
//! une base de monômes (algorithme « xyz », Visscher et al. 1991).

use std::f64::consts::PI;

use engine_core::DVec3;

use crate::{
    AcousticsError,
    eigen::{Matrix, generalized},
    sound::{AIR_DENSITY, SOUND_SPEED, radiation_efficiency},
};

/// Matière élastique isotrope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Elastic {
    density: f64,
    young: f64,
    poisson: f64,
    loss: f64,
}

impl Elastic {
    /// Masse volumique (kg/m³), module de Young (Pa), coefficient de Poisson et facteur
    /// de perte (part de l'énergie dissipée par radian).
    pub fn new(density: f64, young: f64, poisson: f64, loss: f64) -> Result<Self, AcousticsError> {
        let positive = |value: f64| value.is_finite() && value > 0.0;
        if !positive(density) || !positive(young) {
            return Err(AcousticsError::InvalidMaterial(
                "masse volumique et module positifs",
            ));
        }
        if !(poisson > -1.0 && poisson < 0.5) {
            return Err(AcousticsError::InvalidMaterial(
                "coefficient de Poisson entre -1 et 0,5",
            ));
        }
        if !(0.0..1.0).contains(&loss) {
            return Err(AcousticsError::InvalidMaterial("perte entre 0 et 1"));
        }
        Ok(Self {
            density,
            young,
            poisson,
            loss,
        })
    }

    /// Masse volumique, en kg/m³.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Coefficient de Poisson.
    pub fn poisson_ratio(&self) -> f64 {
        self.poisson
    }

    /// Module de contact `E / (1 − ν²)`, en Pa.
    pub fn plane_modulus(&self) -> f64 {
        self.young / (1.0 - self.poisson * self.poisson)
    }

    /// Vitesse des ondes de cisaillement, en m/s.
    pub fn shear_speed(&self) -> f64 {
        (self.young / (2.0 * (1.0 + self.poisson) * self.density)).sqrt()
    }
}

/// Une vibration propre. Le déplacement est normé : `∫ ρ φ² dV = 1`.
#[derive(Debug, Clone)]
pub struct Mode {
    /// Pulsation, en rad/s.
    pub pulsation: f64,
    /// Décroissance de l'amplitude, en 1/s : pertes de la matière et son émis.
    pub decay: f64,
    /// Pression à 1 m, en Pa, pour une amplitude modale de 1 (unité `√kg·m/s`).
    pub(crate) loudness: f64,
    shape: Vec<f64>,
}

impl Mode {
    /// Fréquence, en Hz.
    pub fn frequency(&self) -> f64 {
        self.pulsation / (2.0 * PI)
    }
}

/// Vibrations propres d'un corps, dans son repère.
#[derive(Debug, Clone)]
pub struct Modes {
    exponents: Vec<[usize; 3]>,
    center: DVec3,
    half: DVec3,
    /// De la plus grave à la plus aiguë.
    pub modes: Vec<Mode>,
    volume: f64,
    material: Elastic,
}

/// Points et poids de Gauss-Legendre sur `[0, 1]`, exacts jusqu'au degré `2 n − 1`.
fn gauss(n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
            let mut slope = 1.0;
            for _ in 0..50 {
                let (mut before, mut now) = (1.0, x);
                for k in 2..=n {
                    let k = k as f64;
                    (before, now) = (now, ((2.0 * k - 1.0) * x * now - (k - 1.0) * before) / k);
                }
                slope = n as f64 * (x * now - before) / (x * x - 1.0);
                let step = now / slope;
                x -= step;
                if step.abs() < 1e-15 {
                    break;
                }
            }
            (0.5 * (1.0 + x), 1.0 / ((1.0 - x * x) * slope * slope))
        })
        .collect()
}

/// Petit triangle, en coordonnées réduites : les polynômes y varient assez peu pour une
/// intégration à moins de points.
fn small([a, b, c]: [DVec3; 3]) -> bool {
    const SIZE: f64 = 0.4;
    [b - a, c - b, a - c]
        .iter()
        .all(|side| side.length() < SIZE)
}

/// Puissances de 0 à `degree`.
fn powers(x: f64, degree: usize) -> Vec<f64> {
    std::iter::successors(Some(1.0), |p| Some(p * x))
        .take(degree + 1)
        .collect()
}

impl Modes {
    /// Vibrations de fréquence au plus `highest` (Hz) du solide enfermé par ces
    /// triangles, orientés dans le sens direct vus de dehors. Une surface intérieure,
    /// orientée à l'envers, creuse le solide.
    ///
    /// `degree` : degré des polynômes, de 2 à 8. Les fréquences sont trouvées par
    /// excès et se précisent quand il augmente ; le coût croît comme sa puissance 9.
    pub fn new(
        triangles: &[[DVec3; 3]],
        material: Elastic,
        degree: usize,
        highest: f64,
    ) -> Result<Self, AcousticsError> {
        let degree = degree.clamp(2, 8);
        let corners = || triangles.iter().flatten().copied();
        if !corners().all(DVec3::is_finite) {
            return Err(AcousticsError::InvalidShape("sommet non fini"));
        }
        let low = corners().fold(DVec3::MAX, DVec3::min);
        let high = corners().fold(DVec3::MIN, DVec3::max);
        let (center, half) = (0.5 * (low + high), 0.5 * (high - low));
        if triangles.is_empty() || half.min_element() <= 0.0 {
            return Err(AcousticsError::InvalidShape("solide plat ou vide"));
        }
        // Coordonnées réduites à [-1, 1] : la base reste bien conditionnée, même pour
        // une plaque.
        let reduced: Vec<[DVec3; 3]> = triangles
            .iter()
            .map(|t| t.map(|p| (p - center) / half))
            .collect();
        let side = 2 * degree + 1;
        let place = |[l, m, n]: [usize; 3]| (l * side + m) * side + n;
        let mut integral = vec![0.0; side * side * side];
        let (exact, light) = (gauss(degree + 1), gauss(3));
        // Un monôme de degré d est homogène : son intégrale sur le tétraèdre
        // (origine, a, b, c) est 6 V / (d + 3) fois sa moyenne sur le triangle.
        for [a, b, c] in &reduced {
            let six_volumes = a.dot(b.cross(*c));
            let rule = if small([*a, *b, *c]) { &light } else { &exact };
            for &(u, wu) in rule {
                for &(v, wv) in rule {
                    let p = *a + u * ((*b - *a) + v * (*c - *b));
                    let weight = six_volumes * u * wu * wv;
                    let [x, y, z] = [p.x, p.y, p.z].map(|x| powers(x, 2 * degree));
                    for l in 0..side {
                        for m in 0..side - l {
                            for n in 0..side - l - m {
                                integral[place([l, m, n])] +=
                                    weight * x[l] * y[m] * z[n] / (l + m + n + 3) as f64;
                            }
                        }
                    }
                }
            }
        }
        let jacobian = half.x * half.y * half.z;
        let volume = integral[0] * jacobian;
        if volume.is_nan() || volume <= 1e-9 * jacobian {
            return Err(AcousticsError::InvalidShape("surface ouverte ou retournée"));
        }

        let mut exponents = Vec::new();
        for l in 0..=degree {
            for m in 0..=degree - l {
                for n in 0..=degree - l - m {
                    exponents.push([l, m, n]);
                }
            }
        }
        let count = exponents.len();
        let shear = material.young / (2.0 * (1.0 + material.poisson));
        let lame = material.young * material.poisson
            / ((1.0 + material.poisson) * (1.0 - 2.0 * material.poisson));
        let sizes = half.to_array();
        // ∫ ∂ᵢ f ∂ⱼ g dV, sans le jacobien.
        let slopes = |f: [usize; 3], g: [usize; 3], i: usize, j: usize| {
            if f[i] == 0 || g[j] == 0 {
                return 0.0;
            }
            let mut sum = [f[0] + g[0], f[1] + g[1], f[2] + g[2]];
            sum[i] -= 1;
            sum[j] -= 1;
            (f[i] * g[j]) as f64 * integral[place(sum)] / (sizes[i] * sizes[j])
        };
        let mut mass = Matrix::zeros(3 * count);
        let mut stiffness = Matrix::zeros(3 * count);
        for (a, &f) in exponents.iter().enumerate() {
            for (b, &g) in exponents.iter().enumerate() {
                let same = integral[place([f[0] + g[0], f[1] + g[1], f[2] + g[2]])];
                let grid: [[f64; 3]; 3] =
                    std::array::from_fn(|i| std::array::from_fn(|j| slopes(f, g, i, j)));
                let trace = grid[0][0] + grid[1][1] + grid[2][2];
                for i in 0..3 {
                    mass.set(
                        a + i * count,
                        b + i * count,
                        material.density * jacobian * same,
                    );
                    for j in 0..3 {
                        // Énergie λ (div u)² + 2 μ ε:ε.
                        let mut k = lame * grid[i][j] + shear * grid[j][i];
                        if i == j {
                            k += shear * trace;
                        }
                        stiffness.set(a + i * count, b + j * count, jacobian * k);
                    }
                }
            }
        }
        let (values, vectors) = generalized(&stiffness, &mass)
            .ok_or(AcousticsError::InvalidShape("modes non calculables"))?;

        let mut out = Self {
            exponents,
            center,
            half,
            modes: Vec::new(),
            volume,
            material,
        };
        // Les six premiers sont les mouvements sans déformation.
        for (rank, value) in values.iter().enumerate().skip(6) {
            let pulsation = value.max(0.0).sqrt();
            if pulsation > 2.0 * PI * highest {
                break;
            }
            if pulsation == 0.0 {
                continue;
            }
            out.modes.push(Mode {
                pulsation,
                decay: 0.0,
                loudness: 0.0,
                shape: vectors.row(rank).to_vec(),
            });
        }
        out.radiate(triangles);
        Ok(out)
    }

    /// Son émis par chaque mode : la part qui fait varier le volume comme une sphère
    /// qui respire, le reste comme une sphère qui s'ovalise.
    fn radiate(&mut self, triangles: &[[DVec3; 3]]) {
        let (exact, light) = (gauss(4), gauss(2));
        let mut area = 0.0;
        let mut sums = vec![(0.0, 0.0); self.modes.len()];
        for [a, b, c] in triangles {
            let cross = (*b - *a).cross(*c - *a);
            let twice = cross.length();
            if twice == 0.0 {
                continue;
            }
            area += 0.5 * twice;
            let reduced = [*a, *b, *c].map(|p| p / self.half);
            let rule = if small(reduced) { &light } else { &exact };
            for &(u, wu) in rule {
                for &(v, wv) in rule {
                    let p = *a + u * ((*b - *a) + v * (*c - *b));
                    let basis = self.basis(p);
                    for (mode, (flow, square)) in self.modes.iter().zip(&mut sums) {
                        let normal = displacement(&mode.shape, &basis).dot(cross) / twice;
                        let weight = twice * u * wu * wv;
                        *flow += weight * normal;
                        *square += weight * normal * normal;
                    }
                }
            }
        }
        let radius = (area / (4.0 * PI)).sqrt();
        let impedance = AIR_DENSITY * SOUND_SPEED;
        for (mode, (flow, square)) in self.modes.iter_mut().zip(sums) {
            let x = mode.pulsation / SOUND_SPEED * radius;
            let breathing = (flow * flow / area).min(square);
            let effective = radiation_efficiency(0, x) * breathing
                + radiation_efficiency(2, x) * (square - breathing);
            // Énergie modale 1/2 pour une amplitude 1, puissance ρ c · effective / 2.
            mode.decay = 0.5 * self.material.loss * mode.pulsation + 0.5 * impedance * effective;
            mode.loudness = impedance * (effective / (4.0 * PI)).sqrt();
        }
    }

    fn basis(&self, point: DVec3) -> Vec<f64> {
        let p = (point - self.center) / self.half;
        let degree = self.exponents.last().map_or(0, |e| e[0]);
        let [x, y, z] = [p.x, p.y, p.z].map(|x| powers(x, degree));
        self.exponents
            .iter()
            .map(|&[l, m, n]| x[l] * y[m] * z[n])
            .collect()
    }

    /// Déplacement de chaque mode en ce point du corps, en `1/√kg`.
    pub fn displacements(&self, point: DVec3) -> Vec<DVec3> {
        let basis = self.basis(point);
        self.modes
            .iter()
            .map(|mode| displacement(&mode.shape, &basis))
            .collect()
    }

    /// Point le plus proche dans la boîte englobante, seul domaine où
    /// [`Self::displacements`] a un sens.
    pub fn clamp(&self, point: DVec3) -> DVec3 {
        point.clamp(self.center - self.half, self.center + self.half)
    }

    /// Volume de matière, en m³.
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// Matière.
    pub fn material(&self) -> Elastic {
        self.material
    }

    /// Rayon de la boule de même encombrement, en m.
    pub fn radius(&self) -> f64 {
        // Boîte englobante de volume 8 abc, boule inscrite de rayon (abc)^(1/3).
        (self.half.x * self.half.y * self.half.z).cbrt()
    }
}

fn displacement(shape: &[f64], basis: &[f64]) -> DVec3 {
    let part = |i: usize| -> f64 {
        shape[i * basis.len()..(i + 1) * basis.len()]
            .iter()
            .zip(basis)
            .map(|(a, b)| a * b)
            .sum()
    };
    DVec3::new(part(0), part(1), part(2))
}
