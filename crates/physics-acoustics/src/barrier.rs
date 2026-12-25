//! Un obstacle entre la source et l'auditeur : le son le contourne ou le traverse.

use std::f64::consts::PI;

use engine_core::DVec3;

use crate::{
    AIR_DENSITY, SOUND_SPEED,
    room::{Echo, Passage, Room, Solid},
};

/// Directions essayées autour de l'axe source-auditeur.
const TURNS: usize = 96;
/// Points calculés entre deux directions voisines.
const FINER: usize = 8;
/// Obstacles contournés l'un après l'autre au plus : un mur de briques en compte
/// beaucoup.
const TRIES: usize = 60;
/// Les solides sont grossis d'autant, en m : pas de passage entre deux briques qui se
/// touchent.
const GRAZE: f64 = 1e-3;
/// Au-delà de ce détour après le plus court, en m, le son est négligé.
const FARTHEST: f64 = 6.0;

impl Solid {
    /// Partie de la droite `from + t · direction` dans le solide grossi.
    fn crossed(&self, from: DVec3, direction: DVec3) -> Option<(f64, f64)> {
        let (mut enter, mut leave) = (f64::NEG_INFINITY, f64::INFINITY);
        for face in &self.faces {
            let speed = face.normal.dot(direction);
            let height = face.offset + GRAZE - face.normal.dot(from);
            if speed.abs() < 1e-12 {
                if height <= 0.0 {
                    return None;
                }
            } else if speed < 0.0 {
                enter = enter.max(height / speed);
            } else {
                leave = leave.min(height / speed);
            }
        }
        (leave > enter).then_some((enter, leave))
    }

    /// Longueur du segment `a`-`b` dans le solide.
    fn thickness(&self, a: DVec3, b: DVec3) -> f64 {
        let length = (b - a).length();
        let Some(direction) = (b - a).try_normalize() else {
            return 0.0;
        };
        let toward = self.center - a;
        let along = toward.dot(direction).clamp(0.0, length);
        let reach = self.radius + 2.0 * GRAZE;
        if (toward - along * direction).length_squared() > reach * reach {
            return 0.0;
        }
        self.crossed(a, direction).map_or(0.0, |(enter, leave)| {
            (leave.min(length) - enter.max(0.0)).max(0.0)
        })
    }

    fn contains(&self, point: DVec3) -> bool {
        self.faces
            .iter()
            .all(|face| face.normal.dot(point) < face.offset)
    }

    /// Coupe par le demi-plan `from + x · along + y · side`, `y ≥ 0`.
    fn section(&self, from: DVec3, along: DVec3, side: DVec3) -> Vec<(f64, f64)> {
        let at = (self.center - from).dot(along);
        let far = (self.center - from).length() + self.radius;
        let (low, high) = (at - self.radius, at + self.radius);
        let mut polygon = vec![(low, 0.0), (high, 0.0), (high, far), (low, far)];
        for face in &self.faces {
            let (a, b) = (face.normal.dot(along), face.normal.dot(side));
            let c = face.offset - face.normal.dot(from);
            let over = |(x, y): (f64, f64)| a * x + b * y - c;
            let mut kept = Vec::with_capacity(polygon.len() + 1);
            for (i, &p) in polygon.iter().enumerate() {
                let q: (f64, f64) = polygon[(i + 1) % polygon.len()];
                let (u, v) = (over(p), over(q));
                if u <= 0.0 {
                    kept.push(p);
                }
                if (u < 0.0 && v > 0.0) || (u > 0.0 && v < 0.0) {
                    let part = u / (u - v);
                    kept.push((p.0 + (q.0 - p.0) * part, p.1 + (q.1 - p.1) * part));
                }
            }
            polygon = kept;
        }
        polygon
    }
}

/// Fil tendu de `(0, 0)` à `(length, 0)` par-dessus ces points, tous à `y ≥ 0` : le
/// contour convexe sans sa base. `None` si un bout est enfermé.
fn taut(points: &[(f64, f64)], length: f64) -> Option<Vec<(f64, f64)>> {
    let mut all = points.to_vec();
    all.extend([(0.0, 0.0), (length, 0.0)]);
    all.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let turn = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let half = |points: &mut dyn Iterator<Item = (f64, f64)>| {
        let mut chain: Vec<(f64, f64)> = Vec::new();
        for p in points {
            while chain.len() >= 2
                && turn(chain[chain.len() - 2], chain[chain.len() - 1], p) <= 1e-15
            {
                chain.pop();
            }
            chain.push(p);
        }
        chain.pop();
        chain
    };
    // Sens direct : la base, puis le dessus.
    let mut hull = half(&mut all.iter().copied());
    hull.extend(half(&mut all.iter().rev().copied()));
    let end = hull.iter().position(|&p| p == (length, 0.0))?;
    hull.rotate_left(end);
    let start = hull.iter().position(|&p| p == (0.0, 0.0))?;
    hull.truncate(start + 1);
    hull.reverse();
    Some(hull)
}

/// Un contournement : longueur, et direction de départ vue de l'auditeur.
type Detour = (f64, DVec3);

impl Room {
    /// Les chemins du son direct : droit, ou autour et à travers les obstacles.
    pub(crate) fn direct(&self, ear: DVec3, source: DVec3, own: Option<u64>) -> Vec<Echo> {
        let length = (source - ear).length();
        let straight = Echo {
            distance: length,
            from: (source - ear).normalize_or_zero(),
            kept: 1.0,
            lowest: 0.0,
            bounces: 0,
            passage: Passage::Clear,
        };
        let solids: Vec<&Solid> = self
            .solids
            .iter()
            .filter(|solid| Some(solid.id) != own && !solid.contains(ear))
            .collect();
        let first: Vec<usize> = (0..solids.len())
            .filter(|&i| solids[i].thickness(ear, source) > 0.0)
            .collect();
        if first.is_empty() {
            return vec![straight];
        }
        let mass = first
            .iter()
            .map(|&i| solids[i].density * solids[i].thickness(ear, source))
            .sum();
        let mut out = vec![Echo {
            passage: Passage::Through(mass),
            ..straight
        }];

        let along = out[0].from;
        // Une des directions est la plus verticale possible : le dessus d'un mur.
        let up = (DVec3::Z - along.z * along)
            .try_normalize()
            .unwrap_or(along.any_orthonormal_vector());
        let across = along.cross(up);
        let detours: Vec<Option<Detour>> = (0..TURNS)
            .map(|turn| {
                let angle = 2.0 * PI * turn as f64 / TURNS as f64;
                let side = angle.cos() * up + angle.sin() * across;
                self.around(&solids, &first, (ear, along, side), length)
            })
            .collect();
        let shortest = detours.iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(&(distance, from)) = shortest {
            out.push(Echo {
                distance,
                from,
                passage: Passage::Around(spread(&detours, distance)),
                ..straight
            });
        }
        out
    }

    /// Plus court chemin dans un demi-plan bordé par l'axe.
    fn around(
        &self,
        solids: &[&Solid],
        first: &[usize],
        (ear, along, side): (DVec3, DVec3, DVec3),
        length: f64,
    ) -> Option<Detour> {
        let mut passed = vec![false; solids.len()];
        let mut points = Vec::new();
        let mut new = first.to_vec();
        for _ in 0..TRIES {
            for &i in &new {
                passed[i] = true;
                points.extend(solids[i].section(ear, along, side));
            }
            let path = taut(&points, length)?;
            let path: Vec<DVec3> = path
                .into_iter()
                .map(|(x, y)| ear + x * along + y * side)
                .collect();
            let bends = &path[1..path.len() - 1];
            // Pas de passage sous le sol, ni au ras du sol sous un mur posé.
            if self
                .ground
                .is_some_and(|(height, _)| bends.iter().any(|p| p.z <= height + GRAZE))
            {
                return None;
            }
            new = (0..solids.len())
                .filter(|&i| {
                    !passed[i]
                        && path
                            .windows(2)
                            .any(|pair| solids[i].thickness(pair[0], pair[1]) > 0.0)
                })
                .collect();
            if new.is_empty() {
                let total = path.windows(2).map(|p| (p[1] - p[0]).length()).sum();
                return Some((total, (path[1] - ear).normalize_or_zero()));
            }
        }
        None
    }
}

/// Partage du son selon le détour, en m de plus que le plus court : chaque direction
/// autour de l'axe porte la même part, les directions fermées rien.
fn spread(detours: &[Option<Detour>], shortest: f64) -> Vec<(f64, f64)> {
    let count = detours.len();
    let at = |i: usize| detours[i % count].map(|(length, _)| length);
    let share = 1.0 / (count * FINER) as f64;
    let mut out = Vec::new();
    for i in 0..count {
        // Chaque direction couvre un demi-pas de chaque côté.
        let Some(here) = at(i) else { continue };
        let (before, after) = (at(i + count - 1), at(i + 1));
        // Parabole par les trois directions ; droite ou constante s'il en manque.
        let (slope, bend) = match (before, after) {
            (Some(b), Some(a)) => (0.5 * (a - b), 0.5 * (a + b) - here),
            (Some(b), None) => (here - b, 0.0),
            (None, Some(a)) => (a - here, 0.0),
            (None, None) => (0.0, 0.0),
        };
        for step in 0..FINER {
            let t = (step as f64 + 0.5) / FINER as f64 - 0.5;
            let extra = (here + t * (slope + t * bend) - shortest).max(0.0);
            if extra < FARTHEST {
                out.push((extra, share));
            }
        }
    }
    out
}

impl Echo {
    /// Le son après ce chemin, sans son retard ni son atténuation avec la distance.
    /// `sound` est la pression, `rate` valeurs par seconde.
    pub fn filter(&self, sound: &[f32], rate: f64) -> Vec<f32> {
        match &self.passage {
            // Une face trop petite laisse passer les graves autour d'elle.
            Passage::Clear => {
                let keep = (-2.0 * PI * self.lowest / rate).exp() as f32;
                let (mut before, mut high) = (0.0, 0.0);
                sound
                    .iter()
                    .map(|&p| {
                        high = keep * (high + p - before);
                        before = p;
                        high
                    })
                    .collect()
            }
            // Loi de masse d'une paroi souple : 1 / (1 + i π f m / (ρ c)).
            Passage::Through(mass) => {
                let corner = AIR_DENSITY * SOUND_SPEED / (PI * mass);
                let keep = (-2.0 * PI * corner / rate).exp();
                let mut slow = 0.0;
                sound
                    .iter()
                    .map(|&p| {
                        slow = keep * slow + (1.0 - keep) * f64::from(p);
                        slow as f32
                    })
                    .collect()
            }
            Passage::Around(parts) => {
                let place = |extra: f64| extra / SOUND_SPEED * rate;
                let last = parts.iter().map(|p| place(p.0)).fold(0.0, f64::max);
                let mut kernel = vec![0.0_f32; last as usize + 2];
                for &(extra, share) in parts {
                    let at = place(extra);
                    let (rank, part) = (at as usize, at.fract());
                    kernel[rank] += (share * (1.0 - part)) as f32;
                    kernel[rank + 1] += (share * part) as f32;
                }
                let mut out = vec![0.0_f32; sound.len() + kernel.len() - 1];
                for (start, &weight) in kernel.iter().enumerate() {
                    if weight != 0.0 {
                        for (o, p) in out[start..].iter_mut().zip(sound) {
                            *o += weight * p;
                        }
                    }
                }
                out
            }
        }
    }
}
