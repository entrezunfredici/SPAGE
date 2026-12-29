//! Chocs dans l'ordre du temps : trajectoires balayées et instants de contact.

use super::*;

/// À partir de ce nombre de paires qui peuvent se toucher, leurs prédictions sont
/// réparties sur plusieurs cœurs. Une prédiction coûte 10 à 25 µs (mesuré dans un
/// tas), réveiller les fils à peu près autant.
pub(super) const PARALLEL_PAIRS: usize = 8;

/// Au-delà, un corps n'est plus suivi choc par choc.
pub(super) const IMPACTS_PER_BODY: u32 = 32;

/// À partir de ce nombre de pièces, les paires à prédire de nouveau après un
/// choc sont cherchées dans une [`Grid`] plutôt que parmi toutes les pièces.
const GRID_ITEMS: usize = 256;
/// Une boîte qui couvrirait plus de cellules est rangée à part, et proposée à
/// chaque recherche.
const GRID_SPAN: i64 = 64;

/// Boîte **prudente** d'une pièce pendant le balayage : celle de sa trajectoire
/// depuis son dernier changement (`track.time`) jusqu'à la fin du pas. Tant que
/// la trajectoire ne change pas, elle contient la boîte que [`predict`] teste à
/// tout instant `now` ultérieur : le départ `at(now)` est sur le segment, la
/// fin est la même et la marge de rotation ne dépend pas de `now`. Élargie d'un
/// cheveu pour couvrir l'arrondi.
fn reach_box(item: &Item<'_>, track: &Track, (radius, h): (f64, f64)) -> Bounds {
    let end = track.position + track.motion * (1.0 - track.time);
    let bounds = item
        .bounds
        .swept(track.position, end, track.spread(h, radius));
    let hair = 1e-9 * (1.0 + bounds.min.abs().max(bounds.max.abs()).max_element());
    bounds.swept(DVec3::ZERO, DVec3::ZERO, hair)
}

/// Grille uniforme des boîtes prudentes : les pièces qu'un corps qui vient de
/// se choquer peut toucher d'ici la fin du pas. Elle ne fait que trier : chaque
/// paire proposée passe encore par [`predict`], qui décide. Le résultat est donc
/// celui du parcours de toutes les pièces, sans son coût en `N` par choc.
struct Grid {
    cell: f64,
    cells: HashMap<[i64; 3], Vec<usize>>,
    /// Pièces rangées à part : boîte trop grande, infinie (plan) ou invalide.
    large: Vec<usize>,
    /// Cellules occupées par chaque pièce ; `None` si elle est à part.
    placed: Vec<Option<([i64; 3], [i64; 3])>>,
    /// Dernière recherche qui a proposé chaque pièce : sans doublon.
    seen: Vec<u32>,
    search: u32,
}

impl Grid {
    fn new(boxes: &[Bounds]) -> Self {
        let sizes: Vec<f64> = boxes
            .iter()
            .map(|b| (b.max - b.min).max_element())
            .filter(|size| size.is_finite())
            .collect();
        let mean = sizes.iter().sum::<f64>() / sizes.len().max(1) as f64;
        let mut grid = Self {
            cell: (2.0 * mean).max(1e-6),
            cells: HashMap::new(),
            large: Vec::new(),
            placed: vec![None; boxes.len()],
            seen: vec![0; boxes.len()],
            search: 0,
        };
        for (item, bounds) in boxes.iter().enumerate() {
            grid.insert(item, bounds);
        }
        grid
    }

    /// Cellules couvertes, ou `None` si la boîte est trop grande ou invalide.
    fn span(&self, bounds: &Bounds) -> Option<([i64; 3], [i64; 3])> {
        let corner = |p: DVec3| {
            let q = (p / self.cell).floor();
            q.is_finite()
                .then_some([q.x, q.y, q.z])
                .filter(|q| q.iter().all(|v| v.abs() < 1e15))
                .map(|q| q.map(|v| v as i64))
        };
        let (low, high) = (corner(bounds.min)?, corner(bounds.max)?);
        let count: i64 = (0..3).map(|k| high[k] - low[k] + 1).product();
        (count <= GRID_SPAN).then_some((low, high))
    }

    fn each(span: ([i64; 3], [i64; 3]), mut visit: impl FnMut([i64; 3])) {
        let (low, high) = span;
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                for z in low[2]..=high[2] {
                    visit([x, y, z]);
                }
            }
        }
    }

    fn insert(&mut self, item: usize, bounds: &Bounds) {
        let span = self.span(bounds);
        self.placed[item] = span;
        match span {
            Some(span) => {
                let cells = &mut self.cells;
                Self::each(span, |cell| cells.entry(cell).or_default().push(item));
            }
            None => self.large.push(item),
        }
    }

    fn update(&mut self, item: usize, bounds: &Bounds) {
        match self.placed[item] {
            Some(span) => {
                let cells = &mut self.cells;
                Self::each(span, |cell| {
                    if let Some(list) = cells.get_mut(&cell) {
                        list.retain(|&other| other != item);
                    }
                });
            }
            None => self.large.retain(|&other| other != item),
        }
        self.insert(item, bounds);
    }

    /// Pièces dont la boîte prudente peut toucher `bounds`, chacune une fois.
    fn near(&mut self, bounds: &Bounds) -> Vec<usize> {
        self.search = self.search.wrapping_add(1);
        if self.search == 0 {
            self.seen.fill(0);
            self.search = 1;
        }
        let span = self.span(bounds);
        let mut found = Vec::new();
        let (seen, search) = (&mut self.seen, self.search);
        let mut take = |item: usize| {
            if seen[item] != search {
                seen[item] = search;
                found.push(item);
            }
        };
        self.large.iter().for_each(|&item| take(item));
        match span {
            Some(span) => Self::each(span, |cell| {
                if let Some(list) = self.cells.get(&cell) {
                    list.iter().for_each(|&item| take(item));
                }
            }),
            // Boîte de recherche trop grande : toutes les pièces.
            None => (0..self.placed.len()).for_each(take),
        }
        found
    }
}

/// Trajectoire d'un corps pendant le balayage du pas, repéré de 0 à 1.
pub(super) struct Track {
    pub(super) position: DVec3,
    /// Instant auquel `position` et `orientation` sont valables.
    pub(super) time: f64,
    pub(super) orientation: DQuat,
    /// Vitesse angulaire (rad/s) depuis `time`.
    pub(super) angular: DVec3,
    /// Angle déjà parcouru depuis le début du pas (rad).
    pub(super) angle: f64,
    /// Un choc a changé la rotation pendant le pas.
    pub(super) rotated: bool,
    /// Déplacement qu'aurait le corps sur un pas entier.
    pub(super) motion: DVec3,
    pub(super) impacts: u32,
    pub(super) arrested: bool,
    pub(super) version: u32,
    /// Moment cinétique (monde) depuis `time`.
    pub(super) momentum: DVec3,
    /// Corps non sphérique : inverse de l'inertie dans son repère, et celle du
    /// monde au début du pas. `None` pour une inertie isotrope, où la vitesse
    /// angulaire est constante entre deux chocs.
    pub(super) body: Option<(DMat3, DMat3)>,
    /// Orientation dans laquelle l'inertie du corps est exprimée en ce moment.
    pub(super) frame: DQuat,
}

/// Plus grand angle (rad) d'un morceau de rotation sans couple suivie par le
/// balayage.
pub(super) const TURN_PIECE: f64 = 0.05;

/// Inertie non isotrope : sans couple, la vitesse angulaire change avec
/// l'orientation.
pub(super) fn anisotropic(inverse_inertia: DMat3) -> bool {
    let trace = inverse_inertia.x_axis.x + inverse_inertia.y_axis.y + inverse_inertia.z_axis.z;
    let spread = inverse_inertia - DMat3::from_diagonal(DVec3::splat(trace / 3.0));
    inverse_inertia.determinant() != 0.0
        && spread
            .to_cols_array()
            .iter()
            .any(|v| v.abs() > 1e-12 * trace)
}

/// Plus grande somme de ligne, en valeur absolue : majore la plus grande valeur
/// propre.
fn largest_row(matrix: DMat3) -> f64 {
    let rows = matrix.transpose();
    [rows.x_axis, rows.y_axis, rows.z_axis]
        .iter()
        .map(|row| row.abs().element_sum())
        .fold(0.0, f64::max)
}

impl Track {
    fn at(&self, time: f64) -> DVec3 {
        self.position + self.motion * (time - self.time)
    }

    /// Orientation à l'instant `time` du pas (de 0 à 1), `h` la durée du pas :
    /// rotation sans couple entre deux chocs, à moment cinétique constant
    /// (point milieu implicite de [`Spin::turn`] pour un corps non sphérique ;
    /// vitesse angulaire constante, exacte, sinon).
    fn turned(&self, time: f64, h: f64) -> DQuat {
        match self.body {
            Some(_) if time == self.time => self.orientation,
            Some((inverse_inertia, _)) => {
                let mut spin = Spin {
                    orientation: self.orientation,
                    momentum: self.momentum,
                    inverse_inertia,
                };
                // Le point milieu n'est précis que par petits angles : d'un
                // seul coup, la rotation de Cayley plafonne sous le demi-tour
                // (un tétraèdre à 549 rad/s ne ramenait plus son coin).
                let span = (time - self.time) * h;
                let pieces = (self.rate() * span / TURN_PIECE).ceil().clamp(1.0, 4096.0);
                for _ in 0..pieces as usize {
                    spin.turn(span / pieces);
                }
                spin.orientation
            }
            None => (DQuat::from_scaled_axis(self.angular * ((time - self.time) * h))
                * self.orientation)
                .normalize(),
        }
    }

    /// Vitesse angulaire à l'instant `time`.
    fn angular_at(&self, time: f64, h: f64) -> DVec3 {
        match self.body {
            Some((inverse_inertia, _)) => {
                world_inverse(self.turned(time, h), inverse_inertia) * self.momentum
            }
            None => self.angular,
        }
    }

    /// Borne de `|ω|` jusqu'à la fin du pas. Pour un corps non sphérique, `ω`
    /// varie mais `L` et `2E = L · I⁻¹ L` sont constants (le point milieu
    /// implicite les conserve) : avec `λ` la plus grande valeur propre de `I⁻¹`,
    /// `|ω|² = L · I⁻² L ≤ 2 E λ`, et `|ω| ≤ λ |L|`.
    fn rate(&self) -> f64 {
        match self.body {
            Some((inverse_inertia, _)) => {
                let largest = largest_row(inverse_inertia);
                let own = self.orientation.inverse() * self.momentum;
                let twice = own.dot(inverse_inertia * own).max(0.0);
                // Un cheveu pour l'arrondi et la résolution du point milieu.
                let steady = (twice * largest).sqrt() * (1.0 + 1e-6);
                steady.min(self.momentum.length() * largest)
            }
            None => self.angular.length(),
        }
    }

    /// Borne de `|n × ω|` sur une durée `span` (s) qui suit l'instant où la
    /// vitesse angulaire vaut `spin`. Sans couple, `dω/dt = -I⁻¹ (ω × L)` :
    /// `ω` ne s'écarte pas de `spin` de plus de `λ |ω| |L| span`.
    fn turning(&self, normal: DVec3, spin: DVec3, span: f64) -> f64 {
        let across = spin.cross(normal).length();
        match self.body {
            Some((inverse_inertia, _)) => {
                let rate = self.rate();
                let drift = largest_row(inverse_inertia) * rate * self.momentum.length() * span;
                rate.min(across + drift)
            }
            None => across,
        }
    }

    /// Déplacement possible d'un point à `radius` du centre, dû à la rotation
    /// depuis le début du pas jusqu'à sa fin : jamais plus de `2 radius`.
    fn spread(&self, h: f64, radius: f64) -> f64 {
        (radius * (self.angle + self.rate() * (1.0 - self.time) * h)).min(2.0 * radius)
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Event {
    pub(super) time: f64,
    pub(super) pair: (usize, usize),
    pub(super) versions: (u32, u32),
}

impl Ord for Event {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.time
            .total_cmp(&other.time)
            .then_with(|| self.pair.cmp(&other.pair))
            .then_with(|| self.versions.cmp(&other.versions))
    }
}

impl PartialOrd for Event {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Event {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl Eq for Event {}

/// Les boîtes balayées par ces deux pièces de `now` à la fin du pas se touchent.
/// Écarte la plupart des paires, à bas coût.
fn may_meet(
    items: &[Item<'_>],
    tracks: &[Track],
    (radii, h): (&[f64], f64),
    pair: (usize, usize),
    now: f64,
) -> bool {
    let swept = |index: usize| {
        let item = &items[index];
        let track = &tracks[item.body];
        let from = track.at(now);
        let turning = track.spread(h, radii[item.body]);
        item.bounds
            .swept(from, from + track.motion * (1.0 - now), turning)
    };
    swept(pair.0).overlaps(&swept(pair.1))
}

pub(super) fn predict(
    items: &[Item<'_>],
    tracks: &[Track],
    (radii, h): (&[f64], f64),
    (resting, fast): (&[f64], &[(usize, usize)]),
    pair: (usize, usize),
    now: f64,
    ways: &Ways,
) -> Option<Event> {
    let (p, q) = (items[pair.0], items[pair.1]);
    let (a, b) = (&tracks[p.body], &tracks[q.body]);
    let remaining = 1.0 - now;
    let (from_a, from_b) = (a.at(now), b.at(now));
    if !may_meet(items, tracks, (radii, h), pair, now) {
        return None;
    }
    // Un rapprochement aussi lent qu'un appui n'est pas un choc, sauf pour une
    // paire que les appuis ont laissée (`fast`).
    let scale = geometry::scale(p.size, q.size);
    let bodies = (p.body.min(q.body), p.body.max(q.body));
    let slack = if fast.binary_search(&bodies).is_ok() {
        1e-9 * scale
    } else {
        (1e-9 * scale).max(resting[p.body].max(resting[q.body]) * remaining)
    };
    let motion = (a.motion - b.motion) * remaining;
    // Déplacement des points dû à la rotation, sur le reste du pas.
    let spins = (a.rate() * radii[p.body] + b.rate() * radii[q.body]) * remaining * h;
    // Aucun point ne se rapproche plus vite que `|Δx| + spins` : en dessous du
    // seuil d'un appui, aucune branche ne peut trouver de choc.
    if motion.length() + spins <= slack {
        return None;
    }
    // Orientations à `now`, calculées seulement pour une paire qui peut se
    // toucher : la plupart sont écartées par les boîtes ci-dessus.
    let (turn_a, turn_b) = (a.turned(now, h), b.turned(now, h));
    let fraction = if spins <= 1e-9 * scale {
        geometry::impact(p.at(from_a, turn_a), q.at(from_b, turn_b), motion, slack)?
    } else {
        // Avancée conservative avec rotation (Mirtich 1996) : l'écart ne se
        // ferme pas plus vite que le rapprochement des centres selon la normale,
        // plus `|ω| r` pour chaque corps. Avancer de `écart / vitesse` ne
        // dépasse donc jamais le premier contact.
        let at = |u: f64| {
            let time = now + u * remaining;
            (
                p.at(a.at(time), a.turned(time, h)),
                q.at(b.at(time), b.turned(time, h)),
            )
        };
        // Borne plus serrée : la distance reste au moins égale à la séparation
        // selon la normale `n` du début du saut, et un point qui tourne ne se
        // rapproche selon `n` qu'à `|n × ω| r` (borné par [`Track::turning`]).
        // Un cube qui tourne à plat sur le sol ne compte donc plus comme un
        // rapprochement.
        let spin = |track: &Track, turn: DQuat| match track.body {
            Some((inverse_inertia, _)) => world_inverse(turn, inverse_inertia) * track.momentum,
            None => track.angular,
        };
        let (spin_a, spin_b) = (spin(a, turn_a), spin(b, turn_b));
        let left = remaining * h;
        let rate = |normal: DVec3| {
            (-normal.dot(motion)).max(0.0)
                + (a.turning(normal, spin_a, left) * radii[p.body]
                    + b.turning(normal, spin_b, left) * radii[q.body])
                    * left
        };
        let tolerance = 1e-6 * scale;
        // Au contact (`u` atteint), l'avancée ne progresse plus : choc à cet
        // instant si un point approche plus vite qu'un appui, rotation
        // comprise. `collide` retient alors tous les points atteints avant la
        // fin du pas.
        let touch = |u: f64, gap: geometry::Gap, (on_a, on_b): (Piece<'_>, Piece<'_>)| {
            let time = now + u * remaining;
            let left = (1.0 - u) * remaining;
            let found = manifold(
                gap,
                on_a,
                on_b,
                tolerance + gap.distance + (motion.length() + spins) * (1.0 - u),
            )?;
            let (center_a, center_b) = (a.at(time), b.at(time));
            let (speed_a, speed_b) = (a.motion / h, b.motion / h);
            let (spin_a, spin_b) = (a.angular_at(time, h), b.angular_at(time, h));
            let hit = found.points.iter().any(|point| {
                let relative = speed_a + spin_a.cross(point.position - center_a)
                    - speed_b
                    - spin_b.cross(point.position - center_b);
                let approach = -found.normal.dot(relative) * left * h;
                approach > slack * (1.0 - u) && point.gap <= approach + tolerance
            });
            hit.then_some(Event {
                time,
                pair,
                versions: (a.version, b.version),
            })
        };
        // `at(0.0)`, déjà calculé : `now + 0 · remaining = now`.
        let first = (p.at(from_a, turn_a), q.at(from_b, turn_b));
        // Selon cette normale, la séparation ne peut pas se fermer d'ici la fin du pas.
        if ways
            .of(first.0, first.1)
            .is_some_and(|way| geometry::along(first.0, first.1, way) > 2.0 * tolerance + rate(way))
        {
            return None;
        }
        let mut gap = geometry::gap(first.0, first.1)?;
        if gap.distance <= tolerance {
            return touch(0.0, gap, first);
        }
        let mut u = 0.0;
        for _ in 0..ADVANCES {
            let speed = rate(gap.normal);
            u += gap.distance / speed;
            if u >= 1.0 {
                return None;
            }
            let mut moved = at(u);
            // Tant que la normale du saut sépare encore nettement les pièces,
            // leur séparation selon elle minore l'écart : on avance encore, sans
            // recalculer l'écart (deux supports au lieu d'un GJK).
            let enough = (0.25 * gap.distance).max(tolerance);
            for _ in 0..ADVANCES {
                let apart = geometry::along(moved.0, moved.1, gap.normal);
                if apart <= enough {
                    break;
                }
                u += apart / speed;
                if u >= 1.0 {
                    return None;
                }
                moved = at(u);
            }
            gap = geometry::gap(moved.0, moved.1)?;
            if gap.distance <= tolerance {
                break;
            }
            // Les corps glissent ou tournent l'un contre l'autre sans se
            // rapprocher : les sauts ne finiraient pas le pas dans le budget.
            // Même verdict qu'au contact, à cet instant ; un contact plus tardif
            // est repris par `settle`.
            if gap.distance * ADVANCES as f64 <= rate(gap.normal) * (1.0 - u) {
                return touch(u, gap, moved);
            }
        }
        if rate(gap.normal) <= slack {
            return None;
        }
        u
    };
    Some(Event {
        time: now + fraction * remaining,
        pair,
        versions: (a.version, b.version),
    })
}

/// Vrai si un choc peut encore changer la trajectoire du corps. Un décor mobile qui
/// avance sur un corps arrêté le choquerait sinon sans fin, au même instant.
fn reacts(solids: &[Solid], tracks: &[Track], body: usize) -> bool {
    solids[body].inverse_mass > 0.0 && !tracks[body].arrested
}

/// Pas au plus de l'avancée conservative : au-delà, le contact est pris à
/// l'endroit atteint, sans l'avoir dépassé.
pub(super) const ADVANCES: usize = 200;

/// Détection continue : chaque choc est traité à son instant, le plus tôt en
/// premier, puis les trajectoires touchées sont recalculées. Entre deux chocs,
/// chaque corps avance et tourne à vitesse constante.
///
/// `fast` : paires de corps que les appuis ont laissées parce qu'elles
/// approchaient trop vite. Personne d'autre ne les résout : pour elles, tout
/// rapprochement est un choc, même plus lent qu'un appui (un choc voisin peut
/// l'avoir ralenti sous ce seuil).
#[allow(clippy::too_many_arguments)]
pub(super) fn sweep(
    items: &[Item<'_>],
    solids: &mut [Solid],
    radii: &[f64],
    (gained, fast): (&[f64], &[(usize, usize)]),
    forced: &[DVec3],
    time_step: f64,
    gaps: &mut Gaps,
    report: &mut ContactReport,
    log: &mut Log,
) -> Jam {
    let mut tracks: Vec<Track> = solids
        .iter()
        .map(|s| Track {
            position: s.start,
            time: 0.0,
            orientation: s.orientation,
            angular: s.angular,
            angle: 0.0,
            rotated: false,
            motion: s.end - s.start,
            impacts: 0,
            arrested: false,
            version: 0,
            momentum: if s.inverse_inertia.determinant() != 0.0 {
                s.inverse_inertia.inverse() * s.angular
            } else {
                DVec3::ZERO
            },
            body: anisotropic(s.inverse_inertia).then(|| {
                let axes = DMat3::from_quat(s.orientation);
                (
                    axes.transpose() * s.inverse_inertia * axes,
                    s.inverse_inertia,
                )
            }),
            frame: s.orientation,
        })
        .collect();
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let solid = &solids[item.body];
            let turning = tracks[item.body].spread(time_step, radii[item.body]);
            item.bounds.swept(solid.start, solid.end, turning)
        })
        .collect();
    // Déplacement par pas en dessous duquel un rapprochement est un appui.
    let resting: Vec<f64> = gained.iter().map(|g| RESTING * g * time_step).collect();
    // Les premières prédictions sont indépendantes. La file les range par
    // instant puis par paire : leur ordre d'arrivée n'importe pas.
    let pairs = candidates(items, solids, &boxes);
    let look = |&pair: &(usize, usize)| {
        predict(
            items,
            &tracks,
            (radii, time_step),
            (&resting, fast),
            pair,
            0.0,
            gaps.ways(),
        )
    };
    let first: Vec<Event> = gaps
        .compute()
        .map_from(PARALLEL_PAIRS, pairs.len(), |i| look(&pairs[i]))
        .into_iter()
        .flatten()
        .collect();
    let mut queue: BinaryHeap<Reverse<Event>> = first.into_iter().map(Reverse).collect();
    // Construite au premier choc d'une grande scène ; pièces de chaque corps.
    let mut grid: Option<(Grid, Vec<Vec<usize>>)> = None;

    let mut jam = Jam {
        arrested: vec![false; solids.len()],
        last: vec![None; solids.len()],
        impacts: Vec::new(),
        oriented: Vec::new(),
    };
    while let Some(Reverse(event)) = queue.pop() {
        let (p, q) = (items[event.pair.0], items[event.pair.1]);
        let (a, b) = (p.body, q.body);
        if event.versions != (tracks[a].version, tracks[b].version) {
            continue;
        }
        let now = event.time;
        for body in [a, b] {
            let track = &mut tracks[body];
            track.orientation = track.turned(now, time_step);
            track.angle += track.rate() * (now - track.time) * time_step;
            track.position = track.at(now);
            track.time = now;
            // L'impulsion d'un corps non sphérique est calculée avec son
            // inertie et sa vitesse angulaire à l'instant du choc.
            if let Some((inverse_inertia, _)) = track.body {
                let solid = &mut solids[body];
                solid.inverse_inertia = world_inverse(track.orientation, inverse_inertia);
                solid.angular = solid.inverse_inertia * track.momentum;
                track.angular = solid.angular;
                track.frame = track.orientation;
            }
        }
        let centers = (tracks[a].position, tracks[b].position);
        let pieces = (
            p.at(centers.0, tracks[a].orientation),
            q.at(centers.1, tracks[b].orientation),
        );
        let Some(()) = collide(
            solids,
            (a, b),
            pieces,
            centers,
            (radii, gained),
            forced,
            (now, time_step),
            (p.part, q.part),
            gaps,
            log,
        ) else {
            continue;
        };

        for body in [a, b] {
            if solids[body].angular != tracks[body].angular {
                tracks[body].angular = solids[body].angular;
                tracks[body].rotated = true;
                if tracks[body].body.is_some() {
                    tracks[body].momentum =
                        solids[body].inverse_inertia.inverse() * solids[body].angular;
                }
            }
        }
        if solids[a].inverse_mass > 0.0 && solids[b].inverse_mass > 0.0 {
            jam.impacts.push((a, b));
        }

        // Un corps arrêté arrête ceux qui l'atteignent : rien ne se traverse et
        // le nombre de chocs reste borné.
        let contagion = tracks[a].arrested || tracks[b].arrested;
        for body in [a, b] {
            if solids[body].inverse_mass == 0.0 {
                continue;
            }
            let track = &mut tracks[body];
            track.impacts += 1;
            if !track.arrested && (contagion || track.impacts > IMPACTS_PER_BODY) {
                track.arrested = true;
                report.arrested_bodies += 1;
            }
            track.motion = if track.arrested {
                DVec3::ZERO
            } else {
                solids[body].velocity * time_step
            };
            // Un corps arrêté ne tourne plus non plus jusqu'à la fin du pas :
            // sinon sa rotation sur place relance des chocs à l'instant même,
            // sans fin, contre ses voisins arrêtés.
            if track.arrested {
                track.angular = DVec3::ZERO;
                track.momentum = DVec3::ZERO;
            }
            track.version += 1;
        }
        // Le déplacement suit toujours la vitesse. Si la rotation laisse les
        // centres se rapprocher, le contact qui reste est repris par `settle`.

        // Paires à prédire de nouveau. Elles sont indépendantes, et la file les
        // range : leur ordre d'arrivée n'importe pas.
        let mut again: Vec<(usize, usize)> = Vec::new();
        let mut renew = |index: usize, body: usize, other: usize| {
            let item = &items[other];
            let movable = reacts(solids, &tracks, body) || reacts(solids, &tracks, item.body);
            let pair = (index.min(other), index.max(other));
            if solids[body].inverse_mass > 0.0
                && item.body != body
                && movable
                && pair != event.pair
                && may_meet(items, &tracks, (radii, time_step), pair, now)
            {
                again.push(pair);
            }
        };
        if items.len() < GRID_ITEMS {
            for other in 0..items.len() {
                for (index, body) in [(event.pair.0, a), (event.pair.1, b)] {
                    renew(index, body, other);
                }
            }
        } else {
            let box_of = |k: usize| {
                let body = items[k].body;
                reach_box(&items[k], &tracks[body], (radii[body], time_step))
            };
            let (grid, parts) = grid.get_or_insert_with(|| {
                let mut parts = vec![Vec::new(); solids.len()];
                for (k, item) in items.iter().enumerate() {
                    parts[item.body].push(k);
                }
                let boxes: Vec<Bounds> = (0..items.len()).map(box_of).collect();
                (Grid::new(&boxes), parts)
            });
            // Seules les trajectoires de `a` et `b` ont changé.
            for body in [a, b] {
                if solids[body].inverse_mass > 0.0 {
                    for &k in &parts[body] {
                        grid.update(k, &box_of(k));
                    }
                }
            }
            // Un corps fixe ne fait rien prédire (voir `renew`) : la boîte d'un
            // plan, infinie, ferait parcourir toute la grille pour rien.
            for (index, body) in [(event.pair.0, a), (event.pair.1, b)] {
                if solids[body].inverse_mass == 0.0 {
                    continue;
                }
                for other in grid.near(&box_of(index)) {
                    renew(index, body, other);
                }
            }
        }
        // La paire qui vient de se choquer peut se rechoquer avant la fin du
        // pas : la rotation ramène un autre point. Un rapprochement aussi lent
        // qu'un appui (la seule gravité, par exemple) n'est pas un nouveau choc :
        // `settle` le reprend.
        if reacts(solids, &tracks, a) || reacts(solids, &tracks, b) {
            again.push(event.pair);
        }
        let look = |i: usize| {
            let pair = again[i];
            let fast = if pair == event.pair { &[][..] } else { fast };
            let limits = (&resting[..], fast);
            predict(
                items,
                &tracks,
                (radii, time_step),
                limits,
                pair,
                now,
                gaps.ways(),
            )
        };
        let found = gaps.compute().map_from(PARALLEL_PAIRS, again.len(), look);
        queue.extend(found.into_iter().flatten().map(Reverse));
    }

    for (solid, track) in solids.iter_mut().zip(&tracks) {
        // Retour au repère du début du pas, à moment cinétique égal.
        if let Some((_, start)) = track.body
            && solid.inverse_inertia != start
        {
            let momentum = solid.inverse_inertia.inverse() * solid.angular;
            solid.inverse_inertia = start;
            solid.angular = start * momentum;
        }
        if track.impacts > 0 {
            solid.end = if track.arrested {
                track.position
            } else {
                track.at(1.0)
            };
            if track.rotated && !track.arrested {
                solid.turned = Some(track.turned(1.0, time_step));
            }
        }
    }
    jam.arrested = tracks.iter().map(|track| track.arrested).collect();
    jam.last = tracks
        .iter()
        .map(|track| (track.impacts > 0).then_some(track.time))
        .collect();
    jam.oriented = tracks.iter().map(|track| track.orientation).collect();
    jam
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Corps allongé en rotation libre : les bornes de l'avancée conservative
    /// majorent la vitesse angulaire pendant tout le pas.
    #[test]
    fn the_turning_bounds_hold_for_a_tumbling_body() {
        let inverse = DMat3::from_diagonal(DVec3::new(9.0, 1.0, 0.8));
        for momentum in [
            DVec3::new(0.4, 6.0, 0.3),
            DVec3::new(2.0, 0.1, -3.0),
            DVec3::new(0.0, 20.0, 1e-3),
        ] {
            let orientation = DQuat::from_scaled_axis(DVec3::new(0.3, -0.7, momentum.y));
            let track = Track {
                position: DVec3::ZERO,
                time: 0.0,
                orientation,
                angular: DVec3::ZERO,
                angle: 0.0,
                rotated: false,
                motion: DVec3::ZERO,
                impacts: 0,
                arrested: false,
                version: 0,
                momentum,
                body: Some((inverse, world_inverse(orientation, inverse))),
                frame: orientation,
            };
            let h = 1.0 / 120.0;
            let spin = track.angular_at(0.0, h);
            for i in 0..=100 {
                let now = track.angular_at(f64::from(i) / 100.0, h);
                assert!(now.length() <= track.rate(), "{now} rad/s");
                for normal in [DVec3::X, DVec3::Y, DVec3::Z, spin.normalize()] {
                    let across = now.cross(normal).length();
                    assert!(across <= track.turning(normal, spin, h) + 1e-9);
                }
            }
        }
    }

    /// La grille propose, sans doublon, toute boîte qui en touche une autre,
    /// y compris après des déplacements et avec des boîtes immenses (plan).
    #[test]
    fn the_grid_finds_every_overlapping_box() {
        let mut seed = 12_345_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1_u64 << 53) as f64
        };
        let random_box = |next: &mut dyn FnMut() -> f64| {
            let at = DVec3::new(next(), next(), next()) * 20.0 - 10.0;
            let half = DVec3::new(next(), next(), next()) * 0.4 + 0.01;
            Bounds {
                min: at - half,
                max: at + half,
            }
        };
        let mut boxes: Vec<Bounds> = (0..400).map(|_| random_box(&mut next)).collect();
        boxes.push(Bounds {
            min: DVec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
            max: DVec3::new(f64::INFINITY, f64::INFINITY, 0.0),
        });
        // Une longue boîte, comme celle d'un projectile rapide.
        boxes.push(Bounds {
            min: DVec3::new(-9.0, 0.0, 0.0),
            max: DVec3::new(9.0, 0.2, 0.2),
        });
        let mut grid = Grid::new(&boxes);
        for round in 0..3 {
            for k in 0..boxes.len() {
                let mut found = grid.near(&boxes[k]);
                let count = found.len();
                found.sort_unstable();
                found.dedup();
                assert_eq!(found.len(), count, "doublon proposé");
                for (other, bounds) in boxes.iter().enumerate() {
                    if bounds.overlaps(&boxes[k]) {
                        assert!(
                            found.binary_search(&other).is_ok(),
                            "tour {round} : {other} manque pour {k}"
                        );
                    }
                }
            }
            // Des boîtes changent de place, comme après des chocs.
            for k in (round..400).step_by(7) {
                boxes[k] = random_box(&mut next);
                grid.update(k, &boxes[k]);
            }
        }
    }
}
