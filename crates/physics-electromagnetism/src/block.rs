//! Le courant dans l'épaisseur d'une pièce, entre les endroits où d'autres la touchent.

use engine_core::DVec3;

use crate::{Branch, ElectricError, solve};

/// Mailles le long du plus grand côté, sans compter celles des contacts.
const ALONG: f64 = 6.0;
/// Le même nombre, pour [`Block::coarse`].
const FEW: f64 = 4.0;
/// Mailles, à peu près au plus, d'une pièce sans contact.
const LOOSE: f64 = 80.0;
/// Mailles au plus, à peu près, sur la plus grande face d'une pièce maillée finement.
const FINEST: f64 = 300.0;
/// Travail au plus de la factorisation (mailles × largeur de bande²).
const EFFORT: usize = 1_500_000;

/// Un contact sur une face, dans le repère de la pièce, centrée sur l'origine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Port {
    /// Normale qui sort de la pièce : la face est la plus proche de cette direction.
    pub normal: DVec3,
    /// Coins de la boîte qui contient la surface touchée.
    pub low: DVec3,
    /// Coin haut.
    pub high: DVec3,
    /// Aire touchée, en m².
    pub area: f64,
}

/// Une pièce, pour une conductivité de 1 S/m : ce que laissent passer ses contacts, et par où.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    ports: usize,
    /// Conductance entre deux contacts, en m : à multiplier par la conductivité.
    links: Vec<f64>,
    centers: Vec<DVec3>,
    sizes: Vec<DVec3>,
    /// Par contact puis par maille : `−∇φ` fois le volume (m²), `φ` valant 1 sur ce contact et 0
    /// sur les autres.
    flows: Vec<DVec3>,
    /// Entre mailles voisines : leurs rangs et leur conductance (m).
    between: Vec<(usize, usize, f64)>,
    /// Par contact : mailles touchées, conductance (m), et chemin du contact à leur centre.
    entries: Vec<Vec<(usize, f64, DVec3)>>,
    /// Matrice factorisée, en bande.
    factor: Band,
}

/// Une matrice symétrique en bande, `band` termes sous la diagonale, puis son facteur de
/// Cholesky.
#[derive(Debug, Clone, PartialEq)]
struct Band {
    band: usize,
    values: Vec<f64>,
}

impl Band {
    fn new(count: usize, band: usize) -> Self {
        Self {
            band,
            values: vec![0.0; count * (band + 1)],
        }
    }

    /// Le terme de la ligne `i` et de la colonne `j ≤ i`.
    fn at(&mut self, i: usize, j: usize) -> &mut f64 {
        &mut self.values[i * (self.band + 1) + self.band + j - i]
    }

    fn row(&self, i: usize) -> &[f64] {
        &self.values[i * (self.band + 1)..(i + 1) * (self.band + 1)]
    }

    fn factorize(&mut self) {
        let band = self.band;
        let count = self.values.len() / (band + 1);
        for i in 0..count {
            let (done, rest) = self.values.split_at_mut(i * (band + 1));
            let row = &mut rest[..=band];
            for j in i.saturating_sub(band)..i {
                let other = &done[j * (band + 1)..(j + 1) * (band + 1)];
                // Colonnes communes aux deux lignes.
                let shift = i - j;
                let sum: f64 = (row[..band - shift].iter())
                    .zip(&other[shift..band])
                    .map(|(a, b)| a * b)
                    .sum();
                row[band - shift] = (row[band - shift] - sum) / other[band];
            }
            let sum: f64 = row[..band].iter().map(|a| a * a).sum();
            row[band] = (row[band] - sum).sqrt();
        }
    }

    fn solve(&self, x: &mut [f64]) {
        let band = self.band;
        for i in 0..x.len() {
            let (row, first) = (self.row(i), i.saturating_sub(band));
            let sum: f64 = (row[band - (i - first)..band].iter())
                .zip(&x[first..i])
                .map(|(a, b)| a * b)
                .sum();
            x[i] = (x[i] - sum) / row[band];
        }
        for i in (0..x.len()).rev() {
            let (row, first) = (self.row(i), i.saturating_sub(band));
            x[i] /= row[band];
            let own = x[i];
            for (a, y) in row[band - (i - first)..band].iter().zip(&mut x[first..i]) {
                *y -= a * own;
            }
        }
    }
}

/// Part la plus petite d'une maille : assez peu pour ne rien laisser passer.
const EMPTY: f64 = 1e-6;

/// Bords des mailles d'un côté : ses bouts et ceux des contacts, puis des coupes fines près
/// des contacts, où le courant s'écarte, et de plus en plus larges jusqu'à `step`.
fn edges(length: f64, step: f64, ports: &[[f64; 2]]) -> Vec<f64> {
    let half = 0.5 * length;
    let mut marks = vec![-half, half];
    marks.extend(ports.iter().flatten().filter(|x| x.abs() < 0.98 * half));
    marks.sort_by(f64::total_cmp);
    marks.dedup_by(|b, a| *b - *a < 1e-3_f64.min(0.02 * length));
    let size = |x: f64| {
        // Un contact aussi large que la pièce n'écarte pas le courant.
        (ports.iter().filter(|[low, high]| high - low < 0.9 * length))
            .map(|[low, high]| (high - low) / 3.0 + 0.4 * (low - x).max(x - high).max(0.0))
            .fold(step, f64::min)
    };
    let mut edges = vec![-half];
    for pair in marks.windows(2) {
        // Des deux bouts vers le milieu.
        let [mut low, mut high] = [pair[0], pair[1]];
        let mut after = vec![high];
        loop {
            let [a, b] = [size(low), size(high)];
            if high - low <= 1.5 * a.min(b) {
                break;
            }
            if high - low <= a + b {
                edges.push(0.5 * (low + high));
                break;
            }
            if a <= b {
                low += a;
                edges.push(low);
            } else {
                high -= b;
                after.push(high);
            }
        }
        edges.extend(after.into_iter().rev());
    }
    edges
}

impl Block {
    /// Pièce de boîte `size` (m) ; `inside` dit si un point de la boîte est dans la matière,
    /// et vaut `None` pour un pavé plein.
    ///
    /// Volumes finis : `σ S Δφ / d` entre deux mailles voisines, et la demi-épaisseur d'une
    /// maille entre elle et un contact. Un contact est à un seul potentiel.
    pub fn new(
        size: DVec3,
        inside: Option<&dyn Fn(DVec3) -> bool>,
        ports: &[Port],
    ) -> Result<Self, ElectricError> {
        Self::fine(size, inside, ports, f64::INFINITY)
    }

    /// Comme [`Block::new`], avec des mailles d'au plus `grain` (m) tant qu'elles restent en
    /// nombre raisonnable : pour un champ qui varie sur cette longueur.
    pub fn fine(
        size: DVec3,
        inside: Option<&dyn Fn(DVec3) -> bool>,
        ports: &[Port],
        grain: f64,
    ) -> Result<Self, ElectricError> {
        Self::cut(size, inside, ports, grain, ALONG)
    }

    /// Comme [`Block::new`], avec peu de mailles, égales : pour beaucoup de pièces à la fois.
    pub fn coarse(
        size: DVec3,
        inside: Option<&dyn Fn(DVec3) -> bool>,
        ports: &[Port],
    ) -> Result<Self, ElectricError> {
        Self::cut(size, inside, ports, f64::INFINITY, FEW)
    }

    fn cut(
        size: DVec3,
        inside: Option<&dyn Fn(DVec3) -> bool>,
        ports: &[Port],
        grain: f64,
        along: f64,
    ) -> Result<Self, ElectricError> {
        let sound = |x: f64| x.is_finite() && x > 0.0;
        if !size.to_array().into_iter().all(sound)
            || grain.is_nan()
            || ports.iter().any(|p| {
                !(sound(p.area) && p.normal.length() > 0.5 && (p.high - p.low).is_finite())
            })
        {
            return Err(ElectricError::InvalidInput(
                "pièce et contacts de tailles finies",
            ));
        }
        // Sans contact, seuls des tourbillons y passent : des mailles plus larges suffisent.
        let least = if ports.is_empty() {
            (size.element_product() / LOOSE).cbrt()
        } else {
            0.0
        };
        let widest = size.element_product() / size.min_element();
        let grain = grain.max((widest / FINEST).sqrt());
        let step = (size.max_element() / along).max(least).min(grain);
        let axis_of = |port: &Port| {
            let n = port.normal.abs().to_array();
            (0..3).max_by(|&a, &b| n[a].total_cmp(&n[b])).unwrap_or(2)
        };
        let half = 0.5 * size;
        // Une surface touchée a au moins un dixième de millimètre, dans la pièce.
        let span = |port: &Port, a: usize| {
            let low = port.low[a].clamp(-half[a], half[a] - 1e-4_f64.min(half[a]));
            [
                low,
                port.high[a].min(half[a]).max(low + 1e-4_f64.min(half[a])),
            ]
        };
        let split = |marked: bool| {
            [0, 1, 2].map(|a| {
                let marks: Vec<[f64; 2]> = (ports.iter())
                    .filter(|port| marked && axis_of(port) != a)
                    .map(|port| span(port, a))
                    .collect();
                edges(size[a], step, &marks)
            })
        };
        let work = |lines: &[Vec<f64>; 3]| {
            let mut n = [0, 1, 2].map(|a| lines[a].len() - 1);
            n.sort_unstable();
            n[2] * (n[0] * n[1]).pow(3)
        };
        let mut lines = split(along > FEW);
        if work(&lines) > EFFORT {
            lines = split(false);
        }
        let n = [0, 1, 2].map(|a| lines[a].len() - 1);
        // Le côté le plus coupé varie le moins vite : la bande est la plus étroite.
        let mut order = [0, 1, 2];
        order.sort_by_key(|&a| n[a]);
        let mut strides = [0; 3];
        strides[order[0]] = 1;
        strides[order[1]] = n[order[0]];
        strides[order[2]] = n[order[0]] * n[order[1]];
        let band = strides[order[2]];
        let count = n[0] * n[1] * n[2];
        let place = |cell: usize| [0, 1, 2].map(|a| cell / strides[a] % n[a]);
        let width = |a: usize, i: usize| lines[a][i + 1] - lines[a][i];
        let (centers, sizes): (Vec<DVec3>, Vec<DVec3>) = (0..count)
            .map(|cell| {
                let at = place(cell);
                let middle = [0, 1, 2].map(|a| 0.5 * (lines[a][at[a]] + lines[a][at[a] + 1]));
                let wide = [0, 1, 2].map(|a| width(a, at[a]));
                (DVec3::from_array(middle), DVec3::from_array(wide))
            })
            .unzip();

        // Part pleine de chaque maille, sur 27 points.
        let full: Vec<f64> = (centers.iter().zip(&sizes))
            .map(|(center, size)| {
                let Some(inside) = inside else { return 1.0 };
                let held = (0..27).filter(|k| {
                    let at = [k % 3, k / 3 % 3, k / 9].map(|i| f64::from(i - 1) / 3.0);
                    inside(*center + *size * DVec3::from_array(at))
                });
                (held.count() as f64 / 27.0).max(EMPTY)
            })
            .collect();

        // Entre mailles voisines, puis entre contacts et mailles.
        let mut between = Vec::new();
        for cell in 0..count {
            let at = place(cell);
            for a in 0..3 {
                if at[a] + 1 < n[a] {
                    let next = cell + strides[a];
                    let area = sizes[cell][(a + 1) % 3] * sizes[cell][(a + 2) % 3];
                    let gap = 0.5 * (sizes[cell][a] / full[cell] + sizes[next][a] / full[next]);
                    between.push((cell, next, area / gap));
                }
            }
        }
        let mut entries: Vec<Vec<(usize, f64, DVec3)>> = Vec::new();
        for port in ports {
            let a = axis_of(port);
            let (u, v) = ((a + 1) % 3, (a + 2) % 3);
            let side = port.normal[a].signum();
            // Sur une forme ronde, la première maille pleine en venant du dehors.
            let layer = |start: usize| {
                let at = |k: usize| start + strides[a] * if side > 0.0 { n[a] - 1 - k } else { k };
                (0..n[a]).map(at).find(|cell| full[*cell] > 0.2)
            };
            let [su, sv] = [span(port, u), span(port, v)];
            let share = (port.area / ((su[1] - su[0]) * (sv[1] - sv[0]))).min(1.0);
            let covered = |a: usize, i: usize, s: [f64; 2]| {
                (lines[a][i + 1].min(s[1]) - lines[a][i].max(s[0])).max(0.0)
            };
            let mut touched = Vec::new();
            for i in 0..n[u] {
                for j in 0..n[v] {
                    let area = covered(u, i, su) * covered(v, j, sv);
                    if area > 0.0
                        && let Some(cell) = layer(i * strides[u] + j * strides[v])
                    {
                        let depth = 0.5 * sizes[cell][a];
                        let mut inward = DVec3::ZERO;
                        inward[a] = -side * depth;
                        touched.push((cell, share * full[cell] * area / depth, inward));
                    }
                }
            }
            entries.push(touched);
        }

        // Un contact au bord d'une forme ronde peut ne couvrir aucune maille assez pleine.
        for (touched, port) in entries.iter_mut().zip(ports) {
            if touched.is_empty() {
                let x = 0.5 * (port.low + port.high);
                let far = |c: &usize| centers[*c].distance_squared(x);
                let cell = (0..count)
                    .filter(|c| full[*c] > 0.2)
                    .min_by(|a, b| far(a).total_cmp(&far(b)))
                    .unwrap_or(0);
                let depth = centers[cell].distance(x).max(1e-4);
                touched.push((cell, port.area / depth, centers[cell] - x));
            }
        }

        // Matrice en bande, factorisée par Cholesky ; un second membre par contact.
        let mut factor = Band::new(count, band);
        for &(a, b, g) in &between {
            *factor.at(a, a) += g;
            *factor.at(b, b) += g;
            *factor.at(b, a) -= g;
        }
        for (cell, g, _) in entries.iter().flatten() {
            *factor.at(*cell, *cell) += g;
        }
        if ports.is_empty() {
            // Sans contact, une maille sert de zéro : rien ne passe par elle, tout y est nul en somme.
            let first = (0..count)
                .max_by(|a, b| full[*a].total_cmp(&full[*b]))
                .unwrap_or(0);
            let own = *factor.at(first, first);
            *factor.at(first, first) += own.max(1e-12);
        }
        factor.factorize();
        let mut potentials = vec![vec![0.0; count]; ports.len()];
        for (x, touched) in potentials.iter_mut().zip(&entries) {
            for (cell, g, _) in touched {
                x[*cell] += g;
            }
            factor.solve(x);
        }

        let mut links = vec![0.0; ports.len() * ports.len()];
        let mut flows = vec![DVec3::ZERO; ports.len() * count];
        for (p, x) in potentials.iter().enumerate() {
            let flows = &mut flows[p * count..(p + 1) * count];
            for &(a, b, g) in &between {
                let moved = 0.5 * g * (x[a] - x[b]) * (centers[b] - centers[a]);
                flows[a] += moved;
                flows[b] += moved;
            }
            for (q, touched) in entries.iter().enumerate() {
                let own = if p == q { 1.0 } else { 0.0 };
                for &(cell, g, inward) in touched {
                    flows[cell] += g * (own - x[cell]) * inward;
                    if p != q {
                        links[p * ports.len() + q] += g * x[cell];
                    }
                }
            }
        }
        Ok(Self {
            ports: ports.len(),
            links,
            centers,
            sizes,
            flows,
            between,
            entries,
            factor,
        })
    }

    /// Conductance entre les contacts `p` et `q` pour 1 S/m, en m.
    pub fn link(&self, p: usize, q: usize) -> f64 {
        0.5 * (self.links[p * self.ports + q] + self.links[q * self.ports + p])
    }

    /// Centre de chaque maille, dans le repère de la pièce, en m.
    pub fn centers(&self) -> &[DVec3] {
        &self.centers
    }

    /// Champ (A/m) que chaque maille ajoute en son centre quand les courants `flows` (A·m) varient
    /// d'une maille à l'autre, et que des bouts de courant ponctuels oublient :
    /// `c g² rot J / 4π` dans un volume, `c g e rot J / 4π` dans une plaque d'une seule couche,
    /// `g` étant le côté des mailles et `e` l'épaisseur.
    ///
    /// `c` est l'écart entre l'intégrale et la somme sur un réseau cubique ou carré de `x²/r³` :
    /// un tiers de 2,837, ou la moitié de 3,900 (constantes d'Epstein de ces réseaux).
    pub fn twist(&self, flows: &[DVec3]) -> Vec<DVec3> {
        let mut found = vec![DVec3::ZERO; self.centers.len()];
        if flows.len() != found.len() {
            return found;
        }
        let density = |cell: usize| flows[cell] / self.sizes[cell].element_product();
        // Pente de la densité selon chaque axe, moyenne des deux côtés.
        let mut slopes = vec![[(DVec3::ZERO, 0.0); 3]; found.len()];
        let mut layered = [false; 3];
        for &(a, b, _) in &self.between {
            let gap = self.centers[b] - self.centers[a];
            let axis = usize::from(gap.y.abs() > gap.x.abs().max(gap.z.abs()))
                + 2 * usize::from(gap.z.abs() > gap.x.abs().max(gap.y.abs()));
            layered[axis] = true;
            let slope = (density(b) - density(a)) / gap[axis];
            for cell in [a, b] {
                slopes[cell][axis].0 += slope;
                slopes[cell][axis].1 += 1.0;
            }
        }
        let axes = layered.iter().filter(|x| **x).count();
        if axes < 2 {
            return found;
        }
        for ((found, slopes), size) in found.iter_mut().zip(&slopes).zip(&self.sizes) {
            let [x, y, z] = slopes.map(|(sum, count)| sum / f64::max(count, 1.0));
            let turn = DVec3::new(y.z - z.y, z.x - x.z, x.y - y.x);
            *found = match layered.iter().position(|x| !x) {
                Some(thin) => {
                    let mut only = DVec3::ZERO;
                    only[thin] = turn[thin];
                    let side = (size.element_product() / size[thin]).sqrt();
                    0.5 * 3.900 * side * size[thin] * only
                }
                None => 2.837 / 3.0 * size.element_product().cbrt().powi(2) * turn,
            } / (4.0 * std::f64::consts::PI);
        }
        found
    }

    /// Côtés de chaque maille, en m.
    pub fn sizes(&self) -> &[DVec3] {
        &self.sizes
    }

    /// Courant de chaque maille fois sa longueur (A·m), les contacts étant aux potentiels
    /// `potentials` (V), pour une conductivité `conductivity` (S/m).
    pub fn currents(&self, potentials: &[f64], conductivity: f64) -> Vec<DVec3> {
        let count = self.centers.len();
        let mut found = vec![DVec3::ZERO; count];
        for (flows, v) in self.flows.chunks(count).zip(potentials) {
            for (sum, flow) in found.iter_mut().zip(flows) {
                *sum += *flow * (v * conductivity);
            }
        }
        found
    }

    /// Courant de chaque maille fois sa longueur (A·m) par ampère entré par chaque contact et
    /// ressorti par le premier, contact par contact.
    pub fn patterns(&self) -> Result<Vec<Vec<DVec3>>, ElectricError> {
        let mut branches = Vec::new();
        for p in 0..self.ports {
            for q in 0..p {
                if self.link(p, q) > 0.0 {
                    branches.push(Branch {
                        ends: [p, q],
                        resistance: 1.0 / self.link(p, q),
                        emf: 0.0,
                    });
                }
            }
        }
        (0..self.ports)
            .map(|p| {
                let mut fed = vec![0.0; self.ports];
                fed[p] += 1.0;
                fed[0] -= 1.0;
                Ok(self.currents(&solve(self.ports, &branches, &fed)?.potentials, 1.0))
            })
            .collect()
    }

    /// Ce qu'un champ `fields` (V/m, un par maille) fait circuler quand tous les contacts sont
    /// au même potentiel : courant de chaque maille fois sa longueur (A·m), tourbillons fermés
    /// compris, et courant (A) que chaque contact envoie dans le reste du circuit.
    ///
    /// `j = σ (E − ∇φ)`, `φ` étant tel que `div j = 0` et que rien ne sorte ailleurs.
    pub fn swirl(&self, fields: &[DVec3], conductivity: f64) -> (Vec<DVec3>, Vec<f64>) {
        let mut x = vec![0.0; self.centers.len()];
        let drive = |a: usize, b: usize, g: f64| {
            0.5 * g * (fields[a] + fields[b]).dot(self.centers[b] - self.centers[a])
        };
        for &(a, b, g) in &self.between {
            let pushed = drive(a, b, g);
            x[a] -= pushed;
            x[b] += pushed;
        }
        for &(cell, g, inward) in self.entries.iter().flatten() {
            x[cell] += g * fields[cell].dot(inward);
        }
        self.factor.solve(&mut x);
        let mut flows = vec![DVec3::ZERO; x.len()];
        for &(a, b, g) in &self.between {
            let current = conductivity * (g * (x[a] - x[b]) + drive(a, b, g));
            let moved = 0.5 * current * (self.centers[b] - self.centers[a]);
            flows[a] += moved;
            flows[b] += moved;
        }
        let sent = (self.entries.iter())
            .map(|touched| {
                let mut out = 0.0;
                for &(cell, g, inward) in touched {
                    let current = conductivity * g * (fields[cell].dot(inward) - x[cell]);
                    flows[cell] += current * inward;
                    out -= current;
                }
                out
            })
            .collect();
        (flows, sent)
    }
}
