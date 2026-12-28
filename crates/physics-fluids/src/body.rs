//! Corps rigides plongés dans un liquide à surface libre.

use std::f64::consts::PI;

use engine_core::{Compute, DMat3, DQuat, DVec3, Primitive, Shape};

use physics_dynamics::{Fluid, drag_force};
use physics_thermal::Melting;

use crate::{FluidError, Grid, flow::Faces, interface::volume_below};

/// Mailles à partir desquelles mesurer leur distance à un corps est réparti sur les
/// fils.
const FEW: usize = 64;

/// Corps rigide poussé par un [`crate::FreeSurfaceFlow`]. Sa position est son
/// centre de masse.
#[derive(Debug, Clone)]
pub struct Body {
    /// Formes simples, leur centre et leur orientation dans le repère du corps.
    pieces: Vec<(Primitive, DVec3, DQuat)>,
    mass: f64,
    /// En m³.
    volume: f64,
    /// Rayon d'une boule centrée sur le corps et qui le contient, en m.
    extent: f64,
    /// Inertie dans le repère du corps, en kg·m².
    inertia: DMat3,
    /// Inverse de la masse par axe du monde : 0 pour un axe tenu.
    inverse_mass: DVec3,
    spins: bool,
    /// Centre de masse (m).
    pub position: DVec3,
    /// Orientation.
    pub orientation: DQuat,
    /// Vitesse du centre de masse (m/s).
    pub velocity: DVec3,
    /// Vitesse angulaire, dans le repère du monde (rad/s).
    pub angular_velocity: DVec3,
    /// Force extérieure, sans le poids ni l'action du liquide (N).
    pub load: DVec3,
    /// Moment extérieur autour du centre de masse (N·m).
    pub torque: DVec3,
    /// Impulsion et moment d'impulsion reçus du liquide.
    pub(crate) received: [DVec3; 2],
    /// Impulsion de traînée reçue pendant le pas en cours.
    pub(crate) dragged: DVec3,
    /// Capacité thermique, en J/K ; `None` : le corps isole.
    pub(crate) capacity: Option<f64>,
    /// Température, en K ; sans effet si le corps isole.
    pub temperature: f64,
    /// Chaleur reçue du fluide, en J.
    pub(crate) warmed: f64,
    /// Conductivité, en W/(m·K) ; infinie : température uniforme.
    conductivity: f64,
    /// Puissance reçue d'ailleurs que du fluide, partout dans le corps, en W : four à
    /// induction, courant. Sans effet si le corps isole.
    pub heating: f64,
    /// Comment le corps fond ; `None` : jamais.
    pub(crate) melting: Option<Melting>,
}

impl Body {
    /// Corps homogène de masse `mass` (kg), immobile. Formes admises :
    /// boules, capsules, cylindres, pavés et leurs assemblages.
    pub fn new(shape: &dyn Shape, mass: f64, position: DVec3) -> Result<Self, FluidError> {
        if !(mass.is_finite() && mass > 0.0 && position.is_finite()) {
            return Err(FluidError::InvalidInput(
                "corps : masse strictement positive et position finie",
            ));
        }
        let (Some(pieces), Some(properties)) = (shape.primitives(), shape.mass_properties()) else {
            return Err(FluidError::InvalidInput(
                "corps : boules, capsules, cylindres et pavés seulement",
            ));
        };
        let extent = pieces
            .iter()
            .map(|(piece, center, _)| {
                center.length()
                    + match *piece {
                        Primitive::Sphere { radius } => radius,
                        Primitive::Capsule {
                            half_length,
                            radius,
                        } => half_length + radius,
                        Primitive::Cylinder {
                            half_height,
                            radius,
                        } => half_height.hypot(radius),
                        Primitive::Box { half } => half.length(),
                    }
            })
            .fold(0.0, f64::max);
        Ok(Self {
            pieces,
            extent,
            mass,
            volume: properties.volume,
            inertia: properties.inertia * mass,
            inverse_mass: DVec3::splat(1.0 / mass),
            spins: true,
            position,
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            load: DVec3::ZERO,
            torque: DVec3::ZERO,
            dragged: DVec3::ZERO,
            received: [DVec3::ZERO; 2],
            capacity: None,
            temperature: 0.0,
            warmed: 0.0,
            conductivity: f64::INFINITY,
            heating: 0.0,
            melting: None,
        })
    }

    /// Remplace l'inertie (kg·m², repère du corps) d'un corps non homogène.
    pub fn with_inertia(mut self, inertia: DMat3) -> Result<Self, FluidError> {
        if !(inertia.is_finite() && inertia.determinant() > 0.0) {
            return Err(FluidError::InvalidInput("inertie définie positive"));
        }
        self.inertia = inertia;
        Ok(self)
    }

    /// Tient le corps le long des axes désignés : sa vitesse y reste celle donnée.
    pub fn holding(mut self, axes: [bool; 3]) -> Self {
        for (axis, held) in axes.into_iter().enumerate() {
            self.inverse_mass[axis] = if held { 0.0 } else { 1.0 / self.mass };
        }
        self
    }

    /// Garde la vitesse angulaire constante.
    pub fn without_spin(mut self) -> Self {
        self.spins = false;
        self
    }

    /// Donne au corps une température (K), la même partout en lui, et une capacité
    /// thermique (J/K), infinie pour le tenir à cette température. Valable s'il conduit
    /// bien mieux la chaleur que le fluide ne la lui apporte. Sans cet appel, il isole.
    pub fn with_heat(mut self, capacity: f64, temperature: f64) -> Result<Self, FluidError> {
        if !(capacity > 0.0 && temperature.is_finite()) {
            return Err(FluidError::InvalidInput(
                "corps : capacité thermique strictement positive, température finie",
            ));
        }
        self.capacity = Some(capacity);
        self.temperature = temperature;
        Ok(self)
    }

    /// Conductivité (W/(m·K)) d'un corps qui a une température : sa surface est alors plus
    /// froide que sa moyenne quand l'eau bout dessus ([`crate::Quench`]). Sinon infinie.
    pub fn with_conductivity(mut self, conductivity: f64) -> Result<Self, FluidError> {
        if conductivity.is_nan() || conductivity <= 0.0 {
            return Err(FluidError::InvalidInput(
                "corps : conductivité strictement positive",
            ));
        }
        self.conductivity = conductivity;
        Ok(self)
    }

    /// Fait fondre le corps, parti de `temperature` (K), quand il atteint le début de la
    /// fusion : sa matière passe alors à un [`crate::FreeSurfaceFlow`], qui doit être la
    /// même une fois liquide. Sa température est la même partout, comme avec
    /// [`Self::with_heat`] ; il rétrécit en gardant ses proportions.
    pub fn with_melting(self, melting: Melting, temperature: f64) -> Result<Self, FluidError> {
        if temperature > melting.range()[0] {
            return Err(FluidError::InvalidInput("corps encore solide"));
        }
        let capacity = self.mass * melting.solid_capacity();
        let mut body = self.with_heat(capacity, temperature)?;
        body.melting = Some(melting);
        Ok(body)
    }

    /// Masse (kg) que la chaleur reçue au-delà du début de la fusion a fondue, au plus
    /// `most` de celle du corps. Il redescend à cette température et rétrécit.
    pub(crate) fn melt(&mut self, most: f64) -> f64 {
        let (Some(melting), Some(capacity)) = (self.melting, self.capacity) else {
            return 0.0;
        };
        let [start, _] = melting.range();
        let spare = capacity * (self.temperature - start);
        if spare <= 0.0 {
            return 0.0;
        }
        let molten = (spare / melting.molten_energy()).min(most * self.mass);
        let left = 1.0 - molten / self.mass;
        // Ce qui n'a pas pu fondre reste en chaleur.
        let kept = (spare - molten * melting.molten_energy()).max(0.0);
        self.capacity = Some(capacity * left);
        self.temperature = start + kept / (capacity * left);
        let factor = left.cbrt();
        for (piece, center, _) in &mut self.pieces {
            (*piece, *center) = (piece.scaled(factor), *center * factor);
        }
        self.extent *= factor;
        self.volume *= left;
        self.mass *= left;
        self.inertia *= left * factor * factor;
        self.inverse_mass /= left;
        molten
    }

    /// Chaleur reçue du fluide pendant le dernier `advance`, en J.
    pub fn heat_received(&self) -> f64 {
        self.warmed
    }

    /// Volume, en m³.
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// Masse, en kg.
    pub fn mass(&self) -> f64 {
        self.mass
    }

    /// Aire de la surface, en m² ; celle des formes d'un assemblage s'ajoutent, même
    /// jointes.
    pub fn area(&self) -> f64 {
        let own = |piece: &Primitive| match *piece {
            Primitive::Sphere { radius } => 4.0 * PI * radius * radius,
            Primitive::Capsule {
                half_length,
                radius,
            } => 4.0 * PI * radius * (radius + half_length),
            Primitive::Cylinder {
                half_height,
                radius,
            } => 2.0 * PI * radius * (radius + 2.0 * half_height),
            Primitive::Box { half } => 8.0 * (half.x * half.y + half.y * half.z + half.z * half.x),
        };
        self.pieces.iter().map(|(piece, ..)| own(piece)).sum()
    }

    /// Conductance (W/(m²·K)) entre la moyenne du corps et sa surface, en régime établi
    /// dans une boule de même rapport du volume à l'aire : `5 k / R`.
    pub(crate) fn conductance(&self) -> f64 {
        5.0 * self.conductivity * self.area() / (3.0 * self.volume)
    }

    /// Part de la surface contre du liquide, lue dans les mailles qui la touchent.
    /// `outside` : la maille n'est pas prise par un corps.
    pub(crate) fn wet_share(
        &self,
        grid: &Grid,
        fraction: &[f64],
        outside: impl Fn(usize) -> bool,
    ) -> f64 {
        let widest = grid.spacing.into_iter().fold(0.0, f64::max);
        let (sum, count) = (self.cells_within(grid, widest).into_iter())
            .filter(|&i| outside(i) && self.distance(grid.cell_center(i)).0 < widest)
            .fold((0.0, 0.0), |(sum, count), i| {
                (sum + fraction[i], count + 1.0)
            });
        if count > 0.0 { sum / count } else { 0.0 }
    }

    /// Rayon de la boule de même volume, en m.
    pub fn radius(&self) -> f64 {
        (0.75 * self.volume / PI).cbrt()
    }

    /// Impulsion (N·s) et moment d'impulsion autour du centre de masse (N·m·s)
    /// reçus du liquide pendant le dernier `advance`.
    pub fn received(&self) -> [DVec3; 2] {
        self.received
    }

    /// Vrai si le point est sûrement à plus de `margin` du corps : évite le calcul
    /// exact loin de lui.
    pub(crate) fn is_beyond(&self, point: DVec3, margin: f64) -> bool {
        (point - self.position).length_squared() > (self.extent + margin).powi(2)
    }

    /// Mailles qui peuvent être à moins de `margin` du corps.
    pub(crate) fn cells_within(&self, grid: &Grid, margin: f64) -> Vec<usize> {
        grid.around(self.position, self.extent + margin)
    }

    /// Vrai si le point `x` est dans le corps.
    pub fn contains(&self, x: DVec3) -> bool {
        self.distance(x).0 < 0.0
    }

    /// Distance signée au corps, négative dedans, et normale sortante.
    pub(crate) fn distance(&self, point: DVec3) -> (f64, DVec3) {
        let local = self.orientation.inverse() * (point - self.position);
        let (distance, normal) = self
            .pieces
            .iter()
            .map(|(piece, center, turn)| {
                let (d, n) = piece.signed_distance(turn.inverse() * (local - *center));
                (d, *turn * n)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((f64::MAX, DVec3::Z));
        (distance, self.orientation * normal)
    }

    /// Vitesse du corps au point `x`, le long de `axis`.
    pub(crate) fn speed_at(&self, x: DVec3, axis: usize) -> f64 {
        (self.velocity + self.angular_velocity.cross(x - self.position))[axis]
    }

    /// Inverse du tenseur d'inertie dans le repère du monde (1/(kg·m²)) ; nul sans
    /// rotation.
    pub fn inverse_inertia(&self) -> DMat3 {
        if !self.spins {
            return DMat3::ZERO;
        }
        let turn = DMat3::from_quat(self.orientation);
        turn * self.inertia.inverse() * turn.transpose()
    }

    /// Tenseur d'inertie dans le repère du monde (kg·m²).
    pub(crate) fn world_inertia(&self) -> DMat3 {
        let turn = DMat3::from_quat(self.orientation);
        turn * self.inertia * turn.transpose()
    }

    /// 1 le long des axes libres, 0 le long des axes tenus.
    pub(crate) fn free_axes(&self) -> DVec3 {
        self.inverse_mass * self.mass
    }

    /// Vrai si le corps est libre de tourner.
    pub(crate) fn spins(&self) -> bool {
        self.spins
    }

    /// Reçoit l'impulsion et le moment d'impulsion `given`.
    pub(crate) fn push(&mut self, given: [DVec3; 2]) {
        self.velocity += self.inverse_mass * given[0];
        self.angular_velocity += self.inverse_inertia() * given[1];
    }

    /// Effet du poids, de la charge et de la rotation libre pendant `dt`.
    pub(crate) fn kick(&mut self, gravity: DVec3, dt: f64) {
        let inertia = self.world_inertia();
        let spin = self.angular_velocity;
        let gyroscopic = -spin.cross(inertia * spin);
        self.push([
            (gravity * self.mass + self.load) * dt,
            (self.torque + gyroscopic) * dt,
        ]);
    }

    /// Rayon d'une boule centrée sur le corps et qui le contient, en m.
    pub(crate) fn extent(&self) -> f64 {
        self.extent
    }

    /// Reçoit la chaleur `heat` (J).
    pub(crate) fn warm(&mut self, heat: f64) {
        if let Some(capacity) = self.capacity {
            self.temperature += heat / capacity;
            self.warmed += heat;
        }
    }

    /// Mélange les vitesses, la température et ce qui a été reçu avec l'état `start` : un
    /// étage de Runge-Kutta.
    pub(crate) fn blend(&mut self, start: &Self, first: f64, now: f64) {
        self.velocity = first * start.velocity + now * self.velocity;
        self.angular_velocity = first * start.angular_velocity + now * self.angular_velocity;
        self.temperature = first * start.temperature + now * self.temperature;
        self.warmed = first * start.warmed + now * self.warmed;
        for (received, start) in self.received.iter_mut().zip(start.received) {
            *received = first * start + now * *received;
        }
    }

    pub(crate) fn drift(&mut self, dt: f64) {
        self.position += self.velocity * dt;
        let turn = DQuat::from_scaled_axis(self.angular_velocity * dt);
        self.orientation = (turn * self.orientation).normalize();
    }

    pub(crate) fn is_finite(&self) -> bool {
        self.position.is_finite()
            && self.orientation.is_finite()
            && self.velocity.is_finite()
            && self.angular_velocity.is_finite()
            && self.load.is_finite()
            && self.torque.is_finite()
            && self.temperature.is_finite()
    }
}

/// Le liquide autour d'un corps, où se lit la vitesse à laquelle il le croise et
/// où il reçoit la réaction à la traînée.
#[derive(Debug, Clone)]
pub(crate) struct Surroundings {
    /// Pour chaque axe, les faces et la part de liquide qui les entoure.
    faces: [Vec<(usize, f64)>; 3],
    /// Part des alentours occupée par le liquide.
    wet: f64,
}

impl Surroundings {
    /// Une coquille épaisse d'au moins deux mailles, à une demi-maille du corps.
    /// L'écoulement non visqueux dû à la translation d'une boule y a une moyenne
    /// nulle : il ne fausse pas la vitesse du courant.
    pub(crate) fn new(
        grid: &Grid,
        compute: &Compute,
        body: &Body,
        immersion: &Immersion,
        fraction: &[f64],
    ) -> Self {
        let widest = (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .map(|a| grid.spacing[a])
            .fold(0.0, f64::max);
        let shell = 0.5 * widest..0.5 * widest + body.radius().max(2.0 * widest);
        let (mut all, mut wet) = (0.0, 0.0);
        let cells = body.cells_within(grid, shell.end);
        let faces = std::array::from_fn(|axis| {
            if grid.is_invariant(axis) {
                return Vec::new();
            }
            let shares = compute.map_from(FEW, cells.len(), |k| {
                let i = cells[k];
                let before = grid.previous(i, axis, grid.coordinates(i)[axis])?;
                let x = grid.face_center(axis, i);
                (!body.is_beyond(x, shell.end) && shell.contains(&body.distance(x).0)).then(|| {
                    let open = immersion.open(axis, i);
                    (open, 0.5 * open * (fraction[before] + fraction[i]))
                })
            });
            let mut faces = Vec::new();
            for (&i, share) in cells.iter().zip(shares) {
                let Some((open, liquid)) = share else {
                    continue;
                };
                all += open;
                wet += liquid;
                if liquid > 0.0 {
                    faces.push((i, liquid));
                }
            }
            faces
        });
        Self {
            faces,
            wet: if all > 0.0 { wet / all } else { 0.0 },
        }
    }

    /// Traînée pendant `dt` : freine le corps par rapport au liquide qui
    /// l'entoure, de vitesse `velocity`, en proportion de sa part mouillée, et rend
    /// l'impulsion à ce liquide dans `pushed` (`mass` par maille pleine).
    pub(crate) fn drag(
        &self,
        body: &mut Body,
        velocity: &Faces,
        pushed: &mut Faces,
        fluid: &Fluid,
        mass: f64,
        dt: f64,
    ) {
        /// Trop peu de liquide pour y lire une vitesse.
        const DRY: f64 = 1e-3;
        if self.wet < DRY {
            return;
        }
        let amount = |axis: usize| self.faces[axis].iter().map(|(_, part)| part).sum::<f64>();
        let current = DVec3::from_array(std::array::from_fn(|axis| {
            let flow: f64 = self.faces[axis]
                .iter()
                .map(|&(i, part)| part * velocity[axis][i])
                .sum();
            let amount = amount(axis);
            if amount > 0.0 {
                flow / amount
            } else {
                body.velocity[axis]
            }
        }));
        let relative = body.velocity - current;
        let force = self.wet * drag_force(fluid, &body.pieces, body.orientation, relative);
        // Linéairement implicite, axe par axe : ni un corps léger, ni quelques gouttes
        // ne sont renvoyés en arrière. La masse ajoutée est celle d'une boule.
        let heavy = body.mass + 0.5 * fluid.density.0 * body.volume;
        let rate = force.length() * dt / relative.length().max(f64::MIN_POSITIVE);
        let impulse = DVec3::from_array(std::array::from_fn(|axis| {
            let liquid = mass * amount(axis);
            if liquid > 0.0 {
                force[axis] * dt / (1.0 + rate / heavy + rate / liquid)
            } else {
                0.0
            }
        }));
        body.push([impulse, DVec3::ZERO]);
        body.dragged += impulse;
        for (axis, pushed) in pushed.iter_mut().enumerate() {
            let amount = amount(axis);
            for &(i, _) in &self.faces[axis] {
                pushed[i] -= impulse[axis] / (mass * amount);
            }
        }
    }
}

/// Part du pavé de centre `x` et de côtés `size` occupée par `body`.
pub(crate) fn covered(body: &Body, x: DVec3, size: DVec3, parts: [usize; 3]) -> f64 {
    let reach = 0.5 * size.length();
    if body.is_beyond(x, reach) {
        return 0.0;
    }
    let (distance, _) = body.distance(x);
    if distance.abs() >= reach {
        return if distance < 0.0 { 1.0 } else { 0.0 };
    }
    let count: usize = parts.iter().product();
    let small = size / DVec3::from_array(parts.map(|n| n as f64));
    let mut sum = 0.0;
    for part in 0..count {
        let at = [
            part % parts[0],
            part / parts[0] % parts[1],
            part / (parts[0] * parts[1]),
        ];
        let offset = DVec3::from_array(std::array::from_fn(|a| {
            (at[a] as f64 + 0.5) / parts[a] as f64 - 0.5
        }));
        // La petite maille est coupée par le plan tangent.
        let (distance, normal) = body.distance(x + offset * size);
        let slopes = (normal * small).abs();
        let slope = slopes.element_sum();
        sum += volume_below((slopes / slope).to_array(), 0.5 - distance / slope);
    }
    sum / count as f64
}

/// Place des corps dans la grille, à un instant donné.
#[derive(Debug, Clone, Default)]
pub(crate) struct Immersion {
    /// Part libre du volume entourant chaque face. Vide s'il n'y a pas de corps.
    open: Faces,
    /// Pour chaque corps, les faces qu'il couvre : axe, maille, part couverte.
    pub(crate) covers: Vec<Vec<(usize, usize, f64)>>,
}

impl Immersion {
    pub(crate) fn new(grid: &Grid, compute: &Compute, bodies: &[Body]) -> Self {
        if bodies.is_empty() {
            return Self::default();
        }
        let parts = parts(grid);
        let size = DVec3::from_array(grid.spacing);
        let mut open: Faces = std::array::from_fn(|_| vec![1.0; grid.len()]);
        let mut covers = Vec::with_capacity(bodies.len());
        for body in bodies {
            let mut cover = Vec::new();
            let cells = body.cells_within(grid, 0.5 * size.length());
            for (axis, open) in open.iter_mut().enumerate() {
                let shares = compute.map_from(FEW, cells.len(), |k| {
                    let i = cells[k];
                    // Rien ne traverse une paroi, corps ou pas.
                    if grid.is_wall_face(axis, grid.coordinates(i)[axis]) {
                        0.0
                    } else {
                        covered(body, grid.face_center(axis, i), size, parts)
                    }
                });
                for (&i, share) in cells.iter().zip(shares) {
                    // Deux corps au contact ne couvrent pas plus que tout.
                    let share = share.min(open[i]);
                    if share > 0.0 {
                        open[i] -= share;
                        cover.push((axis, i, share));
                    }
                }
            }
            covers.push(cover);
        }
        Self { open, covers }
    }

    /// Ferme les faces presque fermées, de part libre sous `least` : la pression y est
    /// indéterminée, et la vitesse démesurée.
    pub(crate) fn seal(mut self, least: f64) -> Self {
        for (axis, i, share) in self.covers.iter_mut().flatten() {
            let open = &mut self.open[*axis][*i];
            if *open > 0.0 && *open < least {
                *share += *open;
                *open = 0.0;
            }
        }
        self
    }

    /// Part libre autour de la face basse de la maille `i`.
    pub(crate) fn open(&self, axis: usize, i: usize) -> f64 {
        self.open[axis].get(i).copied().unwrap_or(1.0)
    }

    /// Faces parallèles voisines surtout libres. S'il n'y en a pas, la face est pincée
    /// entre deux corps ou contre une paroi.
    pub(crate) fn beside(&self, grid: &Grid, axis: usize, i: usize) -> impl Iterator<Item = usize> {
        (0..3)
            .filter(move |&b| b != axis && !grid.is_invariant(b))
            .flat_map(move |b| [false, true].map(|forward| grid.neighbor(i, b, forward)))
            .flatten()
            .filter(move |&j| self.open(axis, j) > 0.5)
    }

    /// Vrai si toutes les faces de la maille sont dans des corps.
    pub(crate) fn is_closed(&self, grid: &Grid, i: usize) -> bool {
        if self.covers.is_empty() {
            return false;
        }
        let at = grid.coordinates(i);
        (0..3).filter(|&a| !grid.is_invariant(a)).all(|a| {
            // Une paroi compte pour fermée.
            (grid.is_wall_face(a, at[a]) || self.open[a][i] == 0.0)
                && grid
                    .next(i, a, at[a])
                    .is_none_or(|j| self.open[a][j] == 0.0)
        })
    }

    /// Vitesse moyenne du liquide et des corps autour de chaque face.
    pub(crate) fn mix(&self, grid: &Grid, bodies: &[Body], fluid: &Faces) -> Faces {
        let mut mixed = fluid.clone();
        if !self.covers.is_empty() {
            for (mixed, open) in mixed.iter_mut().zip(&self.open) {
                for (u, open) in mixed.iter_mut().zip(open) {
                    *u *= open;
                }
            }
        }
        for (body, cover) in bodies.iter().zip(&self.covers) {
            for &(axis, i, share) in cover {
                mixed[axis][i] += share * body.speed_at(grid.face_center(axis, i), axis);
            }
        }
        mixed
    }

    /// Pour chaque corps, les mailles qu'il borde et le débit que ses vitesses de
    /// translation et de rotation y font entrer (1/m et sans unité) : c'est aussi,
    /// au volume de la maille près, l'effort qu'une pression unité lui applique.
    pub(crate) fn borders(&self, grid: &Grid, bodies: &[Body]) -> Vec<Vec<(usize, [DVec3; 2])>> {
        bodies
            .iter()
            .zip(&self.covers)
            .map(|(body, cover)| {
                let mut sides = Vec::with_capacity(2 * cover.len());
                for &(axis, i, share) in cover {
                    let mut along = DVec3::ZERO;
                    along[axis] = share / grid.spacing[axis];
                    let turn = (grid.face_center(axis, i) - body.position).cross(along);
                    sides.push((i, [-along, -turn]));
                    if let Some(j) = grid.previous(i, axis, grid.coordinates(i)[axis]) {
                        sides.push((j, [along, turn]));
                    }
                }
                sides.sort_by_key(|(i, _)| *i);
                let mut borders: Vec<(usize, [DVec3; 2])> = Vec::new();
                for (i, side) in sides {
                    match borders.last_mut() {
                        Some((last, sum)) if *last == i => {
                            sum[0] += side[0];
                            sum[1] += side[1];
                        }
                        _ => borders.push((i, side)),
                    }
                }
                borders
            })
            .collect()
    }
}

/// Normale sortante du corps qui couvre le centre de chaque maille, s'il y en a un.
pub(crate) fn hidden(grid: &Grid, compute: &Compute, bodies: &[Body]) -> Vec<Option<DVec3>> {
    let mut found: Vec<Option<(f64, DVec3)>> = vec![None; grid.len()];
    for body in bodies {
        let cells = body.cells_within(grid, 0.0);
        let distances = compute.map_from(FEW, cells.len(), |k| {
            let x = grid.cell_center(cells[k]);
            (!body.is_beyond(x, 0.0)).then(|| body.distance(x))
        });
        for (&i, new) in cells.iter().zip(distances) {
            let Some(new) = new.filter(|(distance, _)| *distance < 0.0) else {
                continue;
            };
            if found[i].is_none_or(|old| new.0 < old.0) {
                found[i] = Some(new);
            }
        }
    }
    (found.into_iter())
        .map(|found| found.map(|(_, normal)| normal))
        .collect()
}
/// Subdivisions pour mesurer un volume couvert.
pub(crate) fn parts(grid: &Grid) -> [usize; 3] {
    std::array::from_fn(|a| if grid.is_invariant(a) { 1 } else { 2 })
}

/// Part libre de chaque maille.
pub(crate) fn open_volumes(grid: &Grid, compute: &Compute, bodies: &[Body]) -> Vec<f64> {
    let size = DVec3::from_array(grid.spacing);
    let parts = parts(grid);
    let mut taken = vec![0.0; grid.len()];
    for body in bodies {
        let cells = body.cells_within(grid, 0.5 * size.length());
        let shares = compute.map_from(FEW, cells.len(), |k| {
            covered(body, grid.cell_center(cells[k]), size, parts)
        });
        for (&i, share) in cells.iter().zip(shares) {
            taken[i] += share;
        }
    }
    taken.into_iter().map(|t: f64| (1.0 - t).max(0.0)).collect()
}
