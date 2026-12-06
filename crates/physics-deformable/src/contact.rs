//! Contact d'un solide déformable avec des obstacles rigides **fixes**.
//!
//! Chaque sommet est un point matériel de masse concentrée. S'il pénètre un
//! obstacle, il est ramené à sa surface (projection de position) et sa vitesse
//! est corrigée : restitution de Newton sur la composante normale, frottement de
//! Coulomb sur la composante tangente. Le contact est donc **passif** : il ne
//! crée pas d'énergie. Les obstacles ne bougent pas : pas de réaction sur un
//! corps rigide mobile (voir la fiche).

use glam::{DQuat, DVec3};

use crate::DeformableError;
use crate::rigid::RigidBody;
use crate::solve::{Scheme, Solid, State};

/// Tours d'ensemble actif au plus par pas.
const CONTACT_ROUNDS: usize = 12;

/// Obstacle rigide fixe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Obstacle {
    /// Demi-espace `(x − point) · normal ≤ 0` (le solide est du côté `normal`).
    Plane {
        /// Un point du plan (m).
        point: DVec3,
        /// Normale unitaire, vers l'extérieur de l'obstacle.
        normal: DVec3,
    },
    /// Boule pleine.
    Sphere {
        /// Centre (m).
        center: DVec3,
        /// Rayon (m, `> 0`).
        radius: f64,
    },
    /// Capsule pleine d'axe `z` du repère de la capsule : segment `[−l, l]` élargi
    /// du rayon `r`.
    Capsule {
        /// Centre (m).
        center: DVec3,
        /// Demi-longueur du segment, hors calottes (m, `> 0`).
        half_length: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
        /// Orientation de la capsule.
        orientation: DQuat,
    },
    /// Cylindre plein d'axe `z` du repère du cylindre.
    Cylinder {
        /// Centre (m).
        center: DVec3,
        /// Demi-hauteur (m, `> 0`).
        half_height: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
        /// Orientation du cylindre.
        orientation: DQuat,
    },
    /// Boîte pleine, orientée.
    Box {
        /// Centre (m).
        center: DVec3,
        /// Demi-arêtes (m, `> 0`) dans le repère de la boîte.
        half: DVec3,
        /// Orientation de la boîte.
        orientation: DQuat,
    },
}

fn pack(v: DVec3, w: DVec3) -> [f64; 6] {
    [v.x, v.y, v.z, w.x, w.y, w.z]
}

fn unpack(g: &[f64; 6]) -> (DVec3, DVec3) {
    (DVec3::new(g[0], g[1], g[2]), DVec3::new(g[3], g[4], g[5]))
}

impl Obstacle {
    /// Point de référence de la surface (centre, ou point du plan).
    fn center(&self) -> DVec3 {
        match *self {
            Self::Plane { point, .. } => point,
            Self::Sphere { center, .. }
            | Self::Capsule { center, .. }
            | Self::Cylinder { center, .. }
            | Self::Box { center, .. } => center,
        }
    }

    /// Plan défini par un point et une normale (normalisée ici).
    pub fn plane(point: DVec3, normal: DVec3) -> Result<Self, DeformableError> {
        if !(point.is_finite() && normal.is_finite() && normal.length() > 0.0) {
            return Err(DeformableError::InvalidInput(
                "plan : point et normale finis, normale non nulle",
            ));
        }
        Ok(Self::Plane {
            point,
            normal: normal.normalize(),
        })
    }

    /// Distance signée de `p` à la surface (négative à l'intérieur) et normale
    /// sortante au point le plus proche (ou, à l'intérieur, de la face la plus
    /// proche).
    pub fn signed_distance(&self, p: DVec3) -> (f64, DVec3) {
        match *self {
            Self::Plane { point, normal } => ((p - point).dot(normal), normal),
            Self::Sphere { center, radius } => {
                let offset = p - center;
                let length = offset.length();
                let normal = if length > 0.0 {
                    offset / length
                } else {
                    DVec3::Z
                };
                (length - radius, normal)
            }
            Self::Capsule {
                center,
                half_length,
                radius,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let nearest = DVec3::new(0.0, 0.0, local.z.clamp(-half_length, half_length));
                let offset = local - nearest;
                let length = offset.length();
                let normal = if length > 0.0 {
                    offset / length
                } else {
                    DVec3::X
                };
                (length - radius, orientation * normal)
            }
            Self::Cylinder {
                center,
                half_height,
                radius,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let radial = DVec3::new(local.x, local.y, 0.0);
                let across = radial.length();
                let (qx, qz) = (across - radius, local.z.abs() - half_height);
                let side = if across > 0.0 {
                    radial / across
                } else {
                    DVec3::X
                };
                let up = DVec3::Z * 1.0_f64.copysign(local.z);
                let outside = (qx.max(0.0) * qx.max(0.0) + qz.max(0.0) * qz.max(0.0)).sqrt();
                if outside > 0.0 {
                    let normal = (side * qx.max(0.0) + up * qz.max(0.0)) / outside;
                    (outside, orientation * normal)
                } else if qx >= qz {
                    (qx, orientation * side)
                } else {
                    (qz, orientation * up)
                }
            }
            Self::Box {
                center,
                half,
                orientation,
            } => {
                let local = orientation.inverse() * (p - center);
                let q = local.abs() - half;
                let outside = q.max(DVec3::ZERO);
                if outside.length() > 0.0 {
                    let normal = local.signum() * outside.normalize_or_zero();
                    (outside.length(), orientation * normal)
                } else {
                    // Dedans : la face la plus proche.
                    let axis = if q.x >= q.y && q.x >= q.z {
                        0
                    } else if q.y >= q.z {
                        1
                    } else {
                        2
                    };
                    let mut normal = DVec3::ZERO;
                    normal[axis] = if local[axis] >= 0.0 { 1.0 } else { -1.0 };
                    (q[axis], orientation * normal)
                }
            }
        }
    }
}

/// Surface de contact d'un pas : sa pose au début et à la fin du pas.
struct Surface {
    start: Obstacle,
    end: Obstacle,
    /// Indice du corps rigide qui la porte (`None` : obstacle fixe).
    body: Option<usize>,
}

/// Mouvement d'un corps rigide supposé pendant un pas.
#[derive(Clone, Copy)]
struct Motion {
    velocity: DVec3,
    angular: DVec3,
    /// Centre au début du pas (pour la vitesse d'un point de la surface).
    start: DVec3,
}

impl Motion {
    fn at(&self, p: DVec3) -> DVec3 {
        self.velocity + self.angular.cross(p - self.start)
    }
}

/// Sommet tenu sur une surface pendant le pas.
#[derive(Clone, Copy)]
struct Held {
    normal: DVec3,
    /// Déplacement imposé selon `normal` (m).
    shift: f64,
    surface: usize,
}

/// Résultat d'un passage : état suivant, sommets en contact, impulsion et
/// moment angulaire reçus par chaque corps rigide (autour de son centre).
struct Pass {
    next: State,
    touching: usize,
    impulses: Vec<(DVec3, DVec3)>,
}

/// Passes du point fixe qui repartent de la solution de la passe précédente.
const WARM_PASSES: usize = 12;

/// Itérations au plus du couplage avec les corps rigides.
const BODY_ITERATIONS: usize = 80;

impl Solid {
    /// Avance l'état d'un pas **en tenant compte des contacts dans la résolution** :
    /// un sommet en contact est maintenu sur la surface pendant l'itération de
    /// Newton (ensemble actif), ce qui reste stable pour un solide raide et un
    /// grand pas, contrairement à une projection après coup. Le contact des
    /// sommets est inélastique ; le rebond vient de l'élasticité du solide.
    ///
    /// `friction` est le coefficient de Coulomb (`≥ 0`) : il borne la vitesse
    /// tangentielle retirée à un sommet par `μ J / m`, `J` étant la poussée normale
    /// du pas. Retourne le nombre de sommets en contact. Une erreur laisse l'état
    /// inchangé.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_contacts(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        friction: f64,
    ) -> Result<usize, DeformableError> {
        self.step_with_bodies(
            state,
            loads,
            fixed,
            time_step,
            scheme,
            obstacles,
            &mut [],
            friction,
        )
    }

    /// Comme [`Self::step_with_contacts`], avec en plus des **corps rigides
    /// mobiles**. Chaque corps reçoit l'opposé de l'impulsion que ses surfaces
    /// donnent au solide (normale et frottement), avance sous cette impulsion et
    /// sa charge extérieure, puis change de pose. Le solide voit la surface du
    /// corps se déplacer pendant le pas à la vitesse du corps.
    ///
    /// Le couplage est résolu par point fixe sur la vitesse (linéaire, angulaire)
    /// de chaque corps, avec relaxation d'Aitken : un corps léger sur un solide
    /// lourd ne diverge donc pas. L'erreur `NotConverged` signale un point fixe
    /// non atteint (ensemble de contacts qui oscille) ; l'état et les corps sont
    /// alors inchangés.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_bodies(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        obstacles: &[Obstacle],
        bodies: &mut [RigidBody],
        friction: f64,
    ) -> Result<usize, DeformableError> {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(DeformableError::InvalidInput("frottement ≥ 0"));
        }
        let h = time_step;
        let moving = |b: &RigidBody, v: DVec3, w: DVec3| {
            let center = b.center + v * h;
            let orientation = (DQuat::from_scaled_axis(w * h) * b.orientation).normalize();
            (center, orientation)
        };
        // Vitesses supposées de départ : celles de maintenant.
        let mut guess: Vec<[f64; 6]> = bodies
            .iter()
            .map(|b| pack(b.velocity, b.angular_velocity))
            .collect();
        let mut previous: Vec<Option<[f64; 6]>> = vec![None; bodies.len()];
        let mut relax = vec![0.5_f64; bodies.len()];
        let mut result = None;
        // Solution de la passe précédente : point de départ de la suivante.
        let mut warm: Option<Vec<DVec3>> = None;
        for pass_index in 0..BODY_ITERATIONS.max(1) {
            let mut surfaces: Vec<Surface> = obstacles
                .iter()
                .map(|o| Surface {
                    start: *o,
                    end: *o,
                    body: None,
                })
                .collect();
            let mut motions = Vec::with_capacity(bodies.len());
            for (k, b) in bodies.iter().enumerate() {
                let (v, w) = unpack(&guess[k]);
                let (center, orientation) = moving(b, v, w);
                surfaces.push(Surface {
                    start: b.obstacle_at(b.center, b.orientation),
                    end: b.obstacle_at(center, orientation),
                    body: Some(k),
                });
                motions.push(Motion {
                    velocity: v,
                    angular: w,
                    start: b.center,
                });
            }
            let pass = self.contact_pass(
                state,
                loads,
                fixed,
                time_step,
                scheme,
                &surfaces,
                &motions,
                friction,
                warm.as_deref(),
            )?;
            // Passé WARM_PASSES, retour au calcul à froid : le résultat ne dépend
            // plus de l'historique (l'ensemble de contacts d'un départ à chaud peut
            // différer de celui d'un départ à froid et empêcher le point fixe).
            warm = (pass_index < WARM_PASSES).then(|| pass.next.positions.clone());
            // Vitesses obtenues sous les impulsions reçues.
            let mut worst = 0.0_f64;
            let mut mapped = Vec::with_capacity(bodies.len());
            for (k, b) in bodies.iter().enumerate() {
                let (impulse, angular) = pass.impulses[k];
                let v = b.velocity + (b.load * h + impulse) / b.mass;
                let w = b.angular_velocity + b.inverse_inertia() * (b.torque * h + angular);
                let g = pack(v, w);
                let r: [f64; 6] = std::array::from_fn(|i| g[i] - guess[k][i]);
                let scale = 1e-12 + 1e-6 * g.iter().map(|c| c.abs()).fold(0.0, f64::max);
                worst = worst.max(r.iter().map(|c| c.abs()).fold(0.0, f64::max) / scale);
                mapped.push((g, r));
            }
            if worst <= 1.0 {
                result = Some((pass, mapped));
                break;
            }
            // Relaxation d'Aitken, corps par corps.
            for (k, (_, r)) in mapped.iter().enumerate() {
                if let Some(old) = previous[k] {
                    let d: [f64; 6] = std::array::from_fn(|i| r[i] - old[i]);
                    let denominator: f64 = d.iter().map(|c| c * c).sum();
                    if denominator > 0.0 {
                        let along: f64 = old.iter().zip(&d).map(|(a, b)| a * b).sum();
                        relax[k] = (-relax[k] * along / denominator).clamp(0.02, 1.0);
                    }
                }
                for i in 0..6 {
                    guess[k][i] += relax[k] * r[i];
                }
                previous[k] = Some(*r);
            }
        }
        let (pass, mapped) = result.ok_or(DeformableError::NotConverged("couplage rigide"))?;
        for (b, (g, _)) in bodies.iter_mut().zip(&mapped) {
            let (v, w) = unpack(g);
            let (center, orientation) = moving(b, v, w);
            b.velocity = v;
            b.angular_velocity = w;
            b.center = center;
            b.orientation = orientation;
        }
        *state = pass.next;
        Ok(pass.touching)
    }

    /// Un pas du solide avec des surfaces dont le mouvement est supposé connu.
    #[allow(clippy::too_many_arguments)]
    fn contact_pass(
        &self,
        state: &State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        surfaces: &[Surface],
        motions: &[Motion],
        friction: f64,
        warm: Option<&[DVec3]>,
    ) -> Result<Pass, DeformableError> {
        let n = state.positions.len();
        self.check(&state.positions)?;
        let h = time_step;
        let closest = |p: DVec3, at_end: bool| {
            surfaces
                .iter()
                .enumerate()
                .map(|(k, s)| {
                    let obstacle = if at_end { &s.end } else { &s.start };
                    let (d, normal) = obstacle.signed_distance(p);
                    (d, normal, k)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let speed_of = |surface: usize, p: DVec3| {
            surfaces[surface]
                .body
                .map_or(DVec3::ZERO, |k| motions[k].at(p))
        };
        // Ensemble actif de départ : sommets sur une surface (ou dedans).
        let mut active: Vec<Option<Held>> = state
            .positions
            .iter()
            .map(|p| {
                closest(*p, false)
                    .filter(|(d, _, _)| *d <= 1e-12)
                    .map(|(_, normal, surface)| Held {
                        normal,
                        shift: speed_of(surface, *p).dot(normal) * h,
                        surface,
                    })
            })
            .collect();
        let started: Vec<bool> = active.iter().map(Option::is_some).collect();
        let mut result = None;
        let mut reactions = Vec::new();
        let mut warm = warm.map(<[DVec3]>::to_vec);
        for _ in 0..CONTACT_ROUNDS {
            let mut trial = state.clone();
            let held: Vec<Option<(DVec3, f64)>> = active
                .iter()
                .map(|a| a.map(|a| (a.normal, a.shift)))
                .collect();
            let forces =
                self.step_constrained(&mut trial, loads, fixed, h, scheme, &held, warm.as_deref())?;
            warm = Some(trial.positions.clone());
            let scale = forces.iter().map(|f| f.length()).fold(0.0, f64::max);
            let mut changed = false;
            for i in 0..n {
                match active[i] {
                    None => {
                        if let Some((d, normal, surface)) = closest(trial.positions[i], true)
                            && d < -1e-12
                        {
                            // Le sommet est ramené sur la surface en fin de pas.
                            active[i] = Some(Held {
                                normal,
                                shift: normal.dot(trial.positions[i] - state.positions[i]) - d,
                                surface,
                            });
                            changed = true;
                        }
                    }
                    Some(held) => {
                        // Un sommet qui tirait sur la surface la quitte (seulement
                        // ceux qui y étaient au départ : pas de va-et-vient).
                        if started[i] && forces[i].dot(held.normal) > 1e-9 * scale {
                            active[i] = None;
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                result = Some(trial);
                reactions = forces;
                break;
            }
        }
        let mut next = result.ok_or(DeformableError::NotConverged("ensemble de contacts"))?;
        // Frottement de Coulomb des sommets tenus sur la surface : la poussée normale
        // (impulsion `J = max(0, −n·F) h`) borne la quantité de mouvement tangentielle
        // retirée, `μ J / m` en vitesse, relativement à la surface. Les impulsions
        // reçues par les corps sont celles que reçoivent les sommets, changées de signe.
        let masses = self.masses();
        let mut impulses = vec![(DVec3::ZERO, DVec3::ZERO); motions.len()];
        for i in 0..n {
            let Some(held) = active[i] else { continue };
            let push = (-reactions[i].dot(held.normal)).max(0.0) * h;
            let mut on_node = held.normal * push;
            if friction > 0.0 {
                let relative = next.velocities[i] - speed_of(held.surface, state.positions[i]);
                let tangential = relative - held.normal * relative.dot(held.normal);
                let speed = tangential.length();
                if speed > 0.0 {
                    let removed = (friction * push / masses[i]).min(speed);
                    let change = -tangential * (removed / speed);
                    next.velocities[i] += change;
                    on_node += change * masses[i];
                }
            }
            if let Some(k) = surfaces[held.surface].body {
                let lever = next.positions[i] - surfaces[held.surface].end.center();
                impulses[k].0 -= on_node;
                impulses[k].1 -= lever.cross(on_node);
            }
        }
        // Dernière correction de position (sommets entrés dans un obstacle).
        let ends: Vec<Obstacle> = surfaces.iter().map(|s| s.end).collect();
        self.collide(&mut next, &ends, friction, 0.0)?;
        let touching = active.iter().filter(|a| a.is_some()).count();
        Ok(Pass {
            next,
            touching,
            impulses,
        })
    }

    /// Résout les contacts de l'état avec des obstacles fixes. `friction` est le
    /// coefficient de Coulomb (`≥ 0`), `restitution` celui de Newton (`0..=1`).
    /// Retourne le nombre de sommets corrigés.
    pub fn collide(
        &self,
        state: &mut State,
        obstacles: &[Obstacle],
        friction: f64,
        restitution: f64,
    ) -> Result<usize, DeformableError> {
        self.check(&state.positions)?;
        if state.velocities.len() != state.positions.len()
            || !state.velocities.iter().all(|v| v.is_finite())
        {
            return Err(DeformableError::InvalidInput(
                "vitesses : une par sommet, valeurs finies",
            ));
        }
        if !(friction.is_finite() && friction >= 0.0 && (0.0..=1.0).contains(&restitution)) {
            return Err(DeformableError::InvalidInput(
                "frottement ≥ 0 et restitution dans [0, 1]",
            ));
        }
        let mut corrected = 0;
        for (x, v) in state.positions.iter_mut().zip(&mut state.velocities) {
            let mut touched = false;
            for obstacle in obstacles {
                let (distance, normal) = obstacle.signed_distance(*x);
                if distance >= 0.0 {
                    continue;
                }
                touched = true;
                *x -= normal * distance;
                let approach = v.dot(normal);
                if approach < 0.0 {
                    let tangent = *v - normal * approach;
                    let speed = tangent.length();
                    // Impulsion normale par masse : `(1 + e) |v_n|` ; Coulomb borne
                    // la perte de vitesse tangente.
                    let cut = friction * (1.0 + restitution) * -approach;
                    let kept = if speed > cut { 1.0 - cut / speed } else { 0.0 };
                    *v = tangent * kept - normal * (restitution * approach);
                }
            }
            if touched {
                corrected += 1;
            }
        }
        Ok(corrected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_distances_match_the_geometry() {
        let plane = Obstacle::plane(DVec3::new(0.0, 0.0, 1.0), DVec3::new(0.0, 0.0, 3.0)).unwrap();
        let (d, n) = plane.signed_distance(DVec3::new(5.0, 2.0, 1.5));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::Z);
        let sphere = Obstacle::Sphere {
            center: DVec3::ZERO,
            radius: 2.0,
        };
        let (d, n) = sphere.signed_distance(DVec3::new(3.0, 0.0, 0.0));
        assert!((d - 1.0).abs() <= 1e-15 && n == DVec3::X);
        assert!((sphere.signed_distance(DVec3::new(0.0, 1.0, 0.0)).0 + 1.0).abs() <= 1e-15);
        let cube = Obstacle::Box {
            center: DVec3::ZERO,
            half: DVec3::ONE,
            orientation: DQuat::IDENTITY,
        };
        // Face, arête, sommet, intérieur.
        assert!((cube.signed_distance(DVec3::new(2.0, 0.0, 0.0)).0 - 1.0).abs() <= 1e-15);
        let (d, _) = cube.signed_distance(DVec3::new(2.0, 2.0, 0.0));
        assert!((d - 2.0_f64.sqrt()).abs() <= 1e-15);
        let (d, _) = cube.signed_distance(DVec3::new(2.0, 2.0, 2.0));
        assert!((d - 3.0_f64.sqrt()).abs() <= 1e-15);
        let (d, n) = cube.signed_distance(DVec3::new(0.9, 0.0, 0.0));
        assert!((d + 0.1).abs() <= 1e-15 && n == DVec3::X);
        // Boîte tournée de 45° autour de z : le coin pointe vers x.
        let turned = Obstacle::Box {
            center: DVec3::ZERO,
            half: DVec3::ONE,
            orientation: DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4),
        };
        let (d, _) = turned.signed_distance(DVec3::new(3.0, 0.0, 0.0));
        assert!((d - (3.0 - 2.0_f64.sqrt())).abs() <= 1e-14);
    }

    #[test]
    fn capsule_and_cylinder_distances_match_the_geometry() {
        let capsule = Obstacle::Capsule {
            center: DVec3::ZERO,
            half_length: 1.0,
            radius: 0.5,
            orientation: DQuat::IDENTITY,
        };
        // Calotte, flanc, intérieur.
        let (d, n) = capsule.signed_distance(DVec3::new(0.0, 0.0, 2.0));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::Z);
        let (d, n) = capsule.signed_distance(DVec3::new(1.0, 0.0, 0.3));
        assert!((d - 0.5).abs() <= 1e-15 && n == DVec3::X);
        assert!((capsule.signed_distance(DVec3::new(0.2, 0.0, 0.0)).0 + 0.3).abs() <= 1e-15);
        // Couchée par une rotation de 90° autour de y : l'axe devient x.
        let lying = Obstacle::Capsule {
            center: DVec3::ZERO,
            half_length: 1.0,
            radius: 0.5,
            orientation: DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2),
        };
        assert!((lying.signed_distance(DVec3::new(2.0, 0.0, 0.0)).0 - 0.5).abs() <= 1e-14);
        let cylinder = Obstacle::Cylinder {
            center: DVec3::ZERO,
            half_height: 1.0,
            radius: 0.5,
            orientation: DQuat::IDENTITY,
        };
        // Face, flanc, arête, intérieur.
        let (d, n) = cylinder.signed_distance(DVec3::new(0.1, 0.0, 3.0));
        assert!((d - 2.0).abs() <= 1e-15 && n == DVec3::Z);
        let (d, n) = cylinder.signed_distance(DVec3::new(2.0, 0.0, 0.5));
        assert!((d - 1.5).abs() <= 1e-15 && n == DVec3::X);
        let (d, _) = cylinder.signed_distance(DVec3::new(1.5, 0.0, 2.0));
        assert!((d - 2.0_f64.sqrt()).abs() <= 1e-15);
        let (d, n) = cylinder.signed_distance(DVec3::new(0.4, 0.0, 0.0));
        assert!((d + 0.1).abs() <= 1e-15 && n == DVec3::X);
    }

    #[test]
    fn invalid_planes_are_refused() {
        assert!(Obstacle::plane(DVec3::ZERO, DVec3::ZERO).is_err());
        assert!(Obstacle::plane(DVec3::NAN, DVec3::Z).is_err());
    }
}
