//! Chocs dans l'ordre du temps : trajectoires balayées et instants de contact.

use super::*;

/// Premières prédictions de collision : à partir de ce nombre de paires, on les
/// répartit sur plusieurs cœurs.
pub(super) const PARALLEL_PAIRS: usize = 512;

/// Au-delà, un corps n'est plus suivi choc par choc.
pub(super) const IMPACTS_PER_BODY: u32 = 32;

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

    /// Borne de `|ω|` jusqu'à la fin du pas : `|L|` fois la plus grande valeur
    /// propre de `I⁻¹` (bornée par la plus grande somme de ligne) pour un corps
    /// non sphérique, dont la vitesse angulaire varie.
    fn rate(&self) -> f64 {
        match self.body {
            Some((inverse_inertia, _)) => {
                let rows = inverse_inertia.transpose();
                let largest = [rows.x_axis, rows.y_axis, rows.z_axis]
                    .iter()
                    .map(|row| row.abs().element_sum())
                    .fold(0.0, f64::max);
                self.momentum.length() * largest
            }
            None => self.angular.length(),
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

pub(super) fn predict(
    items: &[Item<'_>],
    tracks: &[Track],
    (radii, h): (&[f64], f64),
    (resting, fast): (&[f64], &[(usize, usize)]),
    pair: (usize, usize),
    now: f64,
) -> Option<Event> {
    let (p, q) = (items[pair.0], items[pair.1]);
    let (a, b) = (&tracks[p.body], &tracks[q.body]);
    let remaining = 1.0 - now;
    let (from_a, from_b) = (a.at(now), b.at(now));
    let (turn_a, turn_b) = (a.turned(now, h), b.turned(now, h));
    let swept = |item: &Item<'_>, track: &Track, from: DVec3| {
        let turning = track.spread(h, radii[item.body]);
        item.bounds
            .swept(from, from + track.motion * remaining, turning)
    };
    if !swept(&p, a, from_a).overlaps(&swept(&q, b, from_b)) {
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
        // rapproche selon `n` qu'à `|n × ω| r`, constant puisque `ω` l'est.
        // Un cube qui tourne à plat sur le sol ne compte donc plus comme un
        // rapprochement. Pour un corps non sphérique, `ω` varie : `|ω|` au plus.
        let turning = |track: &Track, normal: DVec3| match track.body {
            Some(_) => track.rate(),
            None => track.angular.cross(normal).length(),
        };
        let rate = |normal: DVec3| {
            (-normal.dot(motion)).max(0.0)
                + (turning(a, normal) * radii[p.body] + turning(b, normal) * radii[q.body])
                    * remaining
                    * h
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
        let first = at(0.0);
        let mut gap = geometry::gap(first.0, first.1)?;
        if gap.distance <= tolerance {
            return touch(0.0, gap, first);
        }
        let mut u = 0.0;
        for _ in 0..ADVANCES {
            u += gap.distance / rate(gap.normal);
            if u >= 1.0 {
                return None;
            }
            let moved = at(u);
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
        )
    };
    // En dessous, réveiller les threads coûte plus que le calcul.
    let first: Vec<Event> = gaps
        .compute()
        .map_from(PARALLEL_PAIRS, pairs.len(), |i| look(&pairs[i]))
        .into_iter()
        .flatten()
        .collect();
    let mut queue: BinaryHeap<Reverse<Event>> = first.into_iter().map(Reverse).collect();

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

        for (other, item) in items.iter().enumerate() {
            for (index, body) in [(event.pair.0, a), (event.pair.1, b)] {
                let movable = solids[body].inverse_mass + solids[item.body].inverse_mass > 0.0;
                let pair = (index.min(other), index.max(other));
                if solids[body].inverse_mass > 0.0
                    && item.body != body
                    && movable
                    && pair != event.pair
                {
                    queue.extend(
                        predict(
                            items,
                            &tracks,
                            (radii, time_step),
                            (&resting, fast),
                            pair,
                            now,
                        )
                        .map(Reverse),
                    );
                }
            }
        }
        // La paire qui vient de se choquer peut se rechoquer avant la fin du
        // pas : la rotation ramène un autre point. Un rapprochement aussi lent
        // qu'un appui (la seule gravité, par exemple) n'est pas un nouveau choc :
        // `settle` le reprend.
        queue.extend(
            predict(
                items,
                &tracks,
                (radii, time_step),
                (&resting, &[]),
                event.pair,
                now,
            )
            .map(Reverse),
        );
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
