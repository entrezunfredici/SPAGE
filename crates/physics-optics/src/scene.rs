//! Corps éclairés et parcours de la lumière.

use engine_core::{Compute, DQuat, DVec3, Shape};

use crate::{
    Finish, OpticsError, Source, Spectral, blackbody_radiance,
    facets::Facets,
    fresnel::{reflect, reflectance, refract},
    geometry::{Piece, Solid, Span},
    random::Random,
};

/// Rencontres après lesquelles un rayon est abandonné (lumière piégée dans un
/// corps transparent) ; sa puissance est comptée dans [`Report::trapped`].
const MAX_EVENTS: usize = 1000;

/// Paquets suivis d'un bloc par un fil.
const BLOCK: usize = 1024;

/// Ce qu'un corps fait de la lumière.
#[derive(Debug, Clone, PartialEq)]
pub enum Surface {
    /// Corps transparent à surface polie : verre, eau.
    Transparent {
        /// Indice de réfraction.
        index: Spectral,
        /// Coefficient d'absorption `α` (1/m) : il reste `exp(−α d)` après `d`.
        absorption: Spectral,
    },
    /// Métal d'indice complexe `n + i k`. Ce qui n'est pas réfléchi est absorbé en
    /// surface.
    Metal {
        /// Partie réelle `n`.
        index: Spectral,
        /// Partie imaginaire `k`.
        extinction: Spectral,
        /// Poli, satiné ou brossé.
        finish: Finish,
    },
    /// Surface mate opaque : renvoie la part `albedo` également dans toutes les
    /// directions (loi de Lambert), absorbe le reste.
    Matte {
        /// Part réfléchie, entre 0 et 1.
        albedo: Spectral,
    },
}

impl Surface {
    /// La même matière avec cet état de surface ; sans effet hors des métaux.
    pub fn finished(mut self, wanted: Finish) -> Self {
        if let Self::Metal { finish, .. } = &mut self {
            *finish = wanted;
        }
        self
    }

    fn check(&self) -> Result<(), OpticsError> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        let not_negative = |x: f64| x.is_finite() && x >= 0.0;
        let (valid, why) = match self {
            Self::Transparent { index, absorption } => (
                index.all(positive) && absorption.all(not_negative),
                "indice positif et absorption positive ou nulle",
            ),
            Self::Metal {
                index, extinction, ..
            } => (
                index.all(positive) && extinction.all(not_negative),
                "indice positif et extinction positive ou nulle",
            ),
            Self::Matte { albedo } => (
                albedo.all(|x| (0.0..=1.0).contains(&x)),
                "part réfléchie entre 0 et 1",
            ),
        };
        if valid {
            Ok(())
        } else {
            Err(OpticsError::InvalidProperty(why))
        }
    }
}

#[derive(Debug, Clone)]
struct Body {
    surface: Surface,
    orientation: DQuat,
    temperature: f64,
    /// Film d'air entre ce corps et les corps opaques qu'il touche.
    film: bool,
}

/// Corps plongés dans un milieu ambiant transparent et sans absorption.
///
/// Deux corps qui se recouvrent : le premier ajouté l'emporte. Deux corps en
/// contact sont collés optiquement, sauf film d'air ([`Scene::set_air_film`]).
#[derive(Debug, Clone)]
pub struct Scene {
    ambient: f64,
    bodies: Vec<Body>,
    pieces: Vec<(usize, Piece)>,
}

/// Rencontre d'un rayon avec une surface polie ou mate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// Point de rencontre.
    pub point: DVec3,
    /// Distance parcourue depuis l'origine, en m.
    pub distance: f64,
    /// Normale unitaire, du côté d'où vient le rayon.
    pub normal: DVec3,
    /// Corps quitté ; `None` pour le milieu ambiant.
    pub from: Option<usize>,
    /// Corps rencontré ; `None` pour le milieu ambiant.
    pub to: Option<usize>,
}

/// Point où la lumière est renvoyée dans toutes les directions, vu par un rayon.
#[derive(Clone, Copy)]
enum Scatter {
    Matte { normal: DVec3, albedo: f64 },
    Rough(Facets),
}

impl Scatter {
    /// Vers `toward` : part renvoyée par stéradian, cosinus compris, et poids donné à
    /// la visée directe d'un soleil d'angle solide `sun`. Le reste, `1 − poids`, va
    /// au soleil trouvé en poursuivant le rayon.
    fn toward(&self, toward: DVec3, sun: f64) -> (f64, f64) {
        match self {
            Self::Matte { normal, albedo } => {
                let slope = normal.dot(toward).max(0.0);
                (albedo * slope / std::f64::consts::PI, 1.0)
            }
            Self::Rough(facets) => {
                let (share, density) = facets.toward(toward);
                (share, 1.0 / (1.0 + density * sun))
            }
        }
    }
}

/// Soleil : disque lumineux à l'infini, de luminance uniforme.
#[derive(Debug, Clone, PartialEq)]
pub struct Sun {
    direction: DVec3,
    /// Cosinus du demi-angle sous lequel il est vu.
    cosine: f64,
    radiance: Spectral,
}

impl Sun {
    /// `direction` vers le soleil ; `half_angle`, son rayon apparent en radians,
    /// dans `]0, π/2[` (`4,65e-3` pour le vrai) ; `radiance`, sa luminance.
    pub fn new(direction: DVec3, half_angle: f64, radiance: Spectral) -> Result<Self, OpticsError> {
        let direction = direction
            .try_normalize()
            .ok_or(OpticsError::InvalidInput("direction du soleil"))?;
        if !(half_angle > 0.0 && half_angle < std::f64::consts::FRAC_PI_2) {
            return Err(OpticsError::InvalidInput("rayon apparent du soleil"));
        }
        if !radiance.all(|x| x.is_finite() && x >= 0.0) {
            return Err(OpticsError::InvalidProperty("luminance positive ou nulle"));
        }
        Ok(Self {
            direction,
            cosine: half_angle.cos(),
            radiance,
        })
    }

    /// Angle solide du disque, en sr.
    fn solid_angle(&self) -> f64 {
        std::f64::consts::TAU * (1.0 - self.cosine)
    }
}

/// Lumière venant de l'infini.
#[derive(Debug, Clone)]
pub struct Sky<F> {
    /// Luminance selon la direction et la longueur d'onde (m), soleil non compris.
    pub glow: F,
    /// Soleil, qui s'ajoute au reste.
    pub sun: Option<Sun>,
}

/// Fin du parcours d'un rayon.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    /// Absorbé par ce corps.
    Absorbed(usize),
    /// Parti à l'infini dans cette direction.
    Escaped(DVec3),
    /// Encore en route après 1000 rencontres.
    Trapped,
}

/// Bilan d'un éclairement, en W. La somme est la puissance de la source.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    /// Puissance absorbée par chaque corps, dans l'ordre d'ajout.
    pub absorbed: Vec<f64>,
    /// Puissance partie à l'infini.
    pub escaped: f64,
    /// Puissance abandonnée en route.
    pub trapped: f64,
}

impl Scene {
    /// Scène vide dans un milieu d'indice `ambient` (1 pour le vide ; l'air en
    /// est proche).
    pub fn new(ambient: f64) -> Result<Self, OpticsError> {
        if !(ambient.is_finite() && ambient > 0.0) {
            return Err(OpticsError::InvalidProperty("indice ambiant positif"));
        }
        Ok(Self {
            ambient,
            bodies: Vec::new(),
            pieces: Vec::new(),
        })
    }

    /// Ajoute un corps, à `0 K` (il n'émet rien), et rend son numéro. La forme est
    /// centrée sur `position`, comme dans la simulation.
    pub fn add(
        &mut self,
        shape: &dyn Shape,
        position: DVec3,
        orientation: DQuat,
        surface: Surface,
    ) -> Result<usize, OpticsError> {
        let orientation = Self::check_pose(position, orientation)?;
        let pieces = Piece::from_shape(shape, position, orientation)
            .ok_or(OpticsError::InvalidBody("forme sans surface calculable"))?;
        self.insert(pieces, orientation, surface)
    }

    /// Ajoute un corps limité par des triangles, comme [`Self::add`]. La surface
    /// doit être **fermée** (non contrôlé), sommets dans le sens direct vu de
    /// l'extérieur, relatifs à `position`. Coût proportionnel au nombre de
    /// triangles, ou de faces si le corps est convexe.
    pub fn add_mesh(
        &mut self,
        triangles: &[[DVec3; 3]],
        position: DVec3,
        orientation: DQuat,
        surface: Surface,
    ) -> Result<usize, OpticsError> {
        let orientation = Self::check_pose(position, orientation)?;
        let piece = Piece::from_mesh(triangles, position, orientation).ok_or(
            OpticsError::InvalidBody("maillage sans volume, ou tourné vers l'intérieur"),
        )?;
        self.insert(vec![piece], orientation, surface)
    }

    fn check_pose(position: DVec3, orientation: DQuat) -> Result<DQuat, OpticsError> {
        if position.is_finite() && orientation.is_finite() && orientation.length() > 0.0 {
            Ok(orientation.normalize())
        } else {
            Err(OpticsError::InvalidBody("pose finie"))
        }
    }

    fn insert(
        &mut self,
        pieces: Vec<Piece>,
        orientation: DQuat,
        surface: Surface,
    ) -> Result<usize, OpticsError> {
        surface.check()?;
        let body = self.bodies.len();
        self.bodies.push(Body {
            surface,
            orientation,
            temperature: 0.0,
            film: false,
        });
        self.pieces
            .extend(pieces.into_iter().map(|piece| (body, piece)));
        Ok(body)
    }

    /// Température du corps (K), qui le fait briller dans [`Self::radiance`] selon
    /// Planck et Kirchhoff : il émet la part qu'il absorberait.
    pub fn set_temperature(&mut self, body: usize, temperature: f64) -> Result<(), OpticsError> {
        if !(temperature.is_finite() && temperature >= 0.0) {
            return Err(OpticsError::InvalidInput("température positive ou nulle"));
        }
        self.bodies
            .get_mut(body)
            .ok_or(OpticsError::InvalidInput("corps inconnu"))?
            .temperature = temperature;
        Ok(())
    }

    /// Garde un film d'air entre ce corps transparent et les corps opaques qu'il
    /// touche : un solide posé ne colle pas à son support, un liquide si. Sans
    /// interférences : le film est bien plus épais qu'une longueur d'onde.
    pub fn set_air_film(&mut self, body: usize) -> Result<(), OpticsError> {
        self.bodies
            .get_mut(body)
            .ok_or(OpticsError::InvalidInput("corps inconnu"))?
            .film = true;
        Ok(())
    }

    /// Vrai si [`Self::set_air_film`] a été demandé pour ce corps.
    pub fn air_film(&self, body: usize) -> bool {
        self.bodies.get(body).is_some_and(|b| b.film)
    }

    /// Volumes des corps, dans l'ordre d'ajout : de quoi refaire le calcul ailleurs.
    pub fn solids(&self) -> impl Iterator<Item = Solid<'_>> {
        self.pieces.iter().map(|(body, piece)| piece.solid(*body))
    }

    /// Surface et orientation de chaque corps, dans l'ordre des numéros.
    pub fn surfaces(&self) -> impl Iterator<Item = (&Surface, DQuat)> {
        self.bodies.iter().map(|b| (&b.surface, b.orientation))
    }

    /// Première surface rencontrée. `direction` est normalisée ; `None` si le
    /// rayon ne rencontre rien.
    pub fn crossing(&self, origin: DVec3, direction: DVec3) -> Option<Crossing> {
        let direction = direction.try_normalize()?;
        self.next(origin, direction, &mut Vec::new()).1
    }

    /// Directions `(réfléchie, réfractée)` à une surface polie entre deux milieux
    /// transparents ; la seconde manque en réflexion totale. `None` si le corps
    /// rencontré est opaque.
    pub fn split(
        &self,
        crossing: &Crossing,
        direction: DVec3,
        wavelength: f64,
    ) -> Option<(DVec3, Option<DVec3>)> {
        let from = self.index(crossing.from, wavelength)?;
        let to = self.index(crossing.to, wavelength)?;
        let direction = direction.try_normalize()?;
        Some((
            reflect(direction, crossing.normal),
            refract(direction, crossing.normal, from, to),
        ))
    }

    /// Indice d'un milieu transparent.
    fn index(&self, medium: Option<usize>, wavelength: f64) -> Option<f64> {
        match medium.map(|body| &self.bodies[body].surface) {
            None => Some(self.ambient),
            Some(Surface::Transparent { index, .. }) => Some(index.at(wavelength)),
            Some(_) => None,
        }
    }

    /// Milieu de départ et prochain changement de milieu. `spans` est un tampon.
    fn next(
        &self,
        origin: DVec3,
        direction: DVec3,
        spans: &mut Vec<(usize, Span)>,
    ) -> (Option<usize>, Option<Crossing>) {
        // Écart sous lequel deux surfaces sont confondues : bien au-dessus des
        // arrondis sur les positions, bien en dessous des objets.
        let skin = 1e-10 * (1.0 + origin.abs().max_element());
        spans.clear();
        for (body, piece) in &self.pieces {
            piece.spans(origin, direction, |span| {
                if span.exit.t > skin {
                    spans.push((*body, span));
                }
            });
        }
        let medium_after = |t: f64| {
            spans
                .iter()
                .filter(|(_, span)| span.enter.t <= t + skin && span.exit.t > t + skin)
                .map(|(body, _)| *body)
                .min()
        };
        let from = medium_after(0.0);
        let mut t = skin;
        loop {
            let ahead = spans
                .iter()
                .flat_map(|(_, span)| [span.enter.t, span.exit.t])
                .filter(|&side| side > t && side.is_finite())
                .fold(f64::INFINITY, f64::min);
            if ahead.is_infinite() {
                return (from, None);
            }
            let to = medium_after(ahead);
            if to != from {
                // Surface du corps où l'on entre, sinon de celui que l'on quitte.
                let near = |side: f64| (side - ahead).abs() <= skin;
                let normal = spans
                    .iter()
                    .find(|(body, span)| Some(*body) == to && near(span.enter.t))
                    .map(|(_, span)| span.enter.normal)
                    .or_else(|| {
                        spans
                            .iter()
                            .find(|(body, span)| Some(*body) == from && near(span.exit.t))
                            .map(|(_, span)| span.exit.normal)
                    });
                if let Some(normal) = normal {
                    let facing = if normal.dot(direction) > 0.0 {
                        -normal
                    } else {
                        normal
                    };
                    let crossing = Crossing {
                        point: origin + ahead * direction,
                        distance: ahead,
                        normal: facing,
                        from,
                        to,
                    };
                    return (from, Some(crossing));
                }
            }
            t = ahead;
        }
    }

    /// Suit un rayon jusqu'à sa fin. À chaque surface, le hasard choisit entre
    /// réflexion et passage selon leurs parts de puissance. `visit` reçoit chaque
    /// point de passage et, sur une surface mate ou dépolie, sa façon de renvoyer la
    /// lumière.
    fn walk(
        &self,
        (mut origin, mut direction, wavelength): (DVec3, DVec3, f64),
        random: &mut Random,
        mut visit: impl FnMut(DVec3, Option<Scatter>),
    ) -> Outcome {
        let mut spans = Vec::with_capacity(self.pieces.len());
        for _ in 0..MAX_EVENTS {
            let (here, crossing) = self.next(origin, direction, &mut spans);
            let inside = match here.map(|body| (body, &self.bodies[body].surface)) {
                None => self.ambient,
                Some((body, Surface::Transparent { index, absorption })) => {
                    let free_path = -random.uniform().ln() / absorption.at(wavelength);
                    if free_path < crossing.map_or(f64::INFINITY, |c| c.distance) {
                        visit(origin + free_path * direction, None);
                        return Outcome::Absorbed(body);
                    }
                    index.at(wavelength)
                }
                // Départ à l'intérieur d'un corps opaque.
                Some((body, _)) => return Outcome::Absorbed(body),
            };
            let Some(crossing) = crossing else {
                return Outcome::Escaped(direction);
            };
            origin = crossing.point;
            let normal = crossing.normal;
            let cosine = (-direction.dot(normal)).clamp(0.0, 1.0);
            let mirror = |index: f64, extinction: f64| {
                let (s, p) = reflectance(cosine, inside, index, extinction);
                0.5 * (s + p)
            };
            let draw = random.uniform();
            let beyond = crossing.to.map(|body| (body, &self.bodies[body].surface));
            // Du transparent vers l'opaque à travers un film d'air : réflexion, totale
            // en incidence rasante, avant d'atteindre le corps.
            let film = here.is_some_and(|body| self.air_film(body))
                && matches!(
                    beyond,
                    Some((_, Surface::Matte { .. } | Surface::Metal { .. }))
                );
            if film && random.uniform() < mirror(self.ambient, 0.0) {
                visit(origin, None);
                direction = reflect(direction, normal);
                continue;
            }
            let scatter = match beyond {
                Some((_, Surface::Matte { albedo })) => Some(Scatter::Matte {
                    normal,
                    albedo: albedo.at(wavelength),
                }),
                Some((
                    body,
                    Surface::Metal {
                        index,
                        extinction,
                        finish,
                    },
                )) if *finish != Finish::POLISHED => Some(Scatter::Rough(Facets::new(
                    direction,
                    normal,
                    self.bodies[body].orientation,
                    *finish,
                    (inside, index.at(wavelength), extinction.at(wavelength)),
                ))),
                _ => None,
            };
            visit(origin, scatter);
            if let (Some(Scatter::Rough(facets)), Some((body, _))) = (scatter, beyond) {
                match facets.scatter(random) {
                    Some((out, chance)) if draw < chance => direction = out,
                    _ => return Outcome::Absorbed(body),
                }
                continue;
            }
            direction = match beyond {
                Some((body, Surface::Matte { albedo })) => {
                    if draw >= albedo.at(wavelength) {
                        return Outcome::Absorbed(body);
                    }
                    let mut out = random.lambert(normal);
                    if film {
                        // Depuis le film, la lumière rentre dans le corps transparent,
                        // ou en est renvoyée vers la surface mate.
                        loop {
                            let cosine = out.dot(normal).clamp(0.0, 1.0);
                            let (s, p) = reflectance(cosine, self.ambient, inside, 0.0);
                            if random.uniform() >= 0.5 * (s + p) {
                                break;
                            }
                            if random.uniform() >= albedo.at(wavelength) {
                                return Outcome::Absorbed(body);
                            }
                            out = random.lambert(normal);
                        }
                        refract(out, -normal, self.ambient, inside).unwrap_or(out)
                    } else {
                        out
                    }
                }
                Some((
                    body,
                    Surface::Metal {
                        index, extinction, ..
                    },
                )) => {
                    if draw >= mirror(index.at(wavelength), extinction.at(wavelength)) {
                        return Outcome::Absorbed(body);
                    }
                    reflect(direction, normal)
                }
                other => {
                    let beyond = match other {
                        Some((_, Surface::Transparent { index, .. })) => index.at(wavelength),
                        _ => self.ambient,
                    };
                    refract(direction, normal, inside, beyond)
                        .filter(|_| draw >= mirror(beyond, 0.0))
                        .unwrap_or_else(|| reflect(direction, normal))
                }
            };
        }
        Outcome::Trapped
    }

    /// Parcours d'un rayon tiré avec `seed` : points de passage, départ compris, et
    /// fin du trajet. Pour l'affichage et les contrôles.
    pub fn path(
        &self,
        origin: DVec3,
        direction: DVec3,
        wavelength: f64,
        seed: u64,
    ) -> Result<(Vec<DVec3>, Outcome), OpticsError> {
        let ray = Self::check_ray(origin, direction, wavelength)?;
        let mut points = vec![origin];
        let outcome = self.walk(ray, &mut Random::new(seed, 0), |p, _| points.push(p));
        Ok((points, outcome))
    }

    /// Luminance renvoyée par un point éclairé par le soleil seul, vu par un point du
    /// disque tiré au hasard.
    fn sunlight(
        &self,
        sun: &Sun,
        point: DVec3,
        scatter: Scatter,
        wavelength: f64,
        random: &mut Random,
    ) -> f64 {
        let z = 1.0 - random.uniform() * (1.0 - sun.cosine);
        let (sin, cos) = (std::f64::consts::TAU * random.uniform()).sin_cos();
        let side = sun.direction.any_orthonormal_vector();
        let across = cos * side + sin * sun.direction.cross(side);
        let toward = (z * sun.direction + (1.0 - z * z).sqrt() * across).normalize();
        let (share, weight) = scatter.toward(toward, sun.solid_angle());
        if share <= 0.0 || !matches!(self.next(point, toward, &mut Vec::new()), (None, None)) {
            return 0.0;
        }
        sun.radiance.at(wavelength) * sun.solid_angle() * share * weight
    }

    fn check_ray(
        origin: DVec3,
        direction: DVec3,
        wavelength: f64,
    ) -> Result<(DVec3, DVec3, f64), OpticsError> {
        match direction.try_normalize() {
            Some(direction) if origin.is_finite() && wavelength.is_finite() && wavelength > 0.0 => {
                Ok((origin, direction, wavelength))
            }
            _ => Err(OpticsError::InvalidInput("rayon")),
        }
    }

    /// Répartit la puissance d'une source entre les corps, par `packets` paquets
    /// d'énergie égale. L'erreur statistique sur une part `p` est
    /// `√(p (1 − p) / packets)`. Même `seed`, même résultat, quel que soit le
    /// nombre de fils.
    pub fn illuminate(
        &self,
        source: &Source,
        packets: usize,
        seed: u64,
        compute: &Compute,
    ) -> Result<Report, OpticsError> {
        if packets == 0 {
            return Err(OpticsError::InvalidInput("au moins un paquet"));
        }
        let bodies = self.bodies.len();
        // Compte par corps, puis partis et abandonnés.
        let blocks = compute.map_from(2, packets.div_ceil(BLOCK), |block| {
            let mut counts = vec![0u64; bodies + 2];
            for packet in block * BLOCK..((block + 1) * BLOCK).min(packets) {
                let mut random = Random::new(seed, packet as u64);
                let ray = source.emit(&mut random);
                let slot = match self.walk(ray, &mut random, |_, _| {}) {
                    Outcome::Absorbed(body) => body,
                    Outcome::Escaped(_) => bodies,
                    Outcome::Trapped => bodies + 1,
                };
                counts[slot] += 1;
            }
            counts
        });
        let power = |slot: usize| {
            let count: u64 = blocks.iter().map(|counts| counts[slot]).sum();
            source.power() * count as f64 / packets as f64
        };
        Ok(Report {
            absorbed: (0..bodies).map(power).collect(),
            escaped: power(bodies),
            trapped: power(bodies + 1),
        })
    }

    /// Luminance spectrale, en W/(m²·sr·m), que reçoit un observateur placé en
    /// `origin` (dans le milieu ambiant) et regardant vers `direction` : moyenne
    /// sur `samples` parcours, sous la lumière venant de l'infini `sky`.
    ///
    /// Le trajet est suivi à l'envers : par réciprocité, un rayon absorbé par un
    /// corps ramène la luminance du corps noir à la température de ce corps. Le
    /// soleil, trop petit pour être touché au hasard, est visé directement depuis
    /// chaque surface mate ou dépolie ; à travers un corps transparent ou par reflet, il reste
    /// au hasard, d'où des points brillants isolés près des verres.
    pub fn radiance(
        &self,
        origin: DVec3,
        direction: DVec3,
        wavelength: f64,
        samples: usize,
        seed: u64,
        sky: &Sky<impl Fn(DVec3, f64) -> f64>,
    ) -> Result<f64, OpticsError> {
        let ray = Self::check_ray(origin, direction, wavelength)?;
        if samples == 0 {
            return Err(OpticsError::InvalidInput("au moins un parcours"));
        }
        let total: f64 = (0..samples)
            .map(|sample| {
                let mut random = Random::new(seed, sample as u64);
                let mut aim = Random::new(!seed, sample as u64);
                let mut lit = 0.0;
                // Dernier départ : une surface mate ou dépolie a déjà compté, en tout
                // ou en partie, le soleil vu sans obstacle.
                let mut last = None;
                let outcome = self.walk(ray, &mut random, |point, scatter| {
                    last = scatter;
                    if let (Some(sun), Some(scatter)) = (&sky.sun, scatter) {
                        lit += self.sunlight(sun, point, scatter, wavelength, &mut aim);
                    }
                });
                let end = match outcome {
                    Outcome::Absorbed(body) => {
                        blackbody_radiance(wavelength, self.bodies[body].temperature)
                    }
                    Outcome::Escaped(direction) => {
                        let sun = sky
                            .sun
                            .as_ref()
                            .filter(|sun| sun.direction.dot(direction) >= sun.cosine)
                            .map_or(0.0, |sun| {
                                let counted = last.map_or(0.0, |scatter: Scatter| {
                                    scatter.toward(direction, sun.solid_angle()).1
                                });
                                (1.0 - counted) * sun.radiance.at(wavelength)
                            });
                        sun + (sky.glow)(direction, wavelength)
                    }
                    Outcome::Trapped => 0.0,
                };
                lit + end
            })
            .sum();
        Ok(total / samples as f64)
    }
}
