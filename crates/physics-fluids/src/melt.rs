//! Chaleur d'un liquide à surface libre, qui fond ou durcit. Voir
//! `.agents/knowledge/physics/thermodynamics/melting-liquid.md`.

use std::f64::consts::PI;

use engine_core::{Compute, DVec3};
use physics_thermal::{Melting, Vaporization};

use crate::{
    Body, FluidError, Grid, Quench, ThermalWall,
    boil::{Boiling, MOST_VOID},
    interface::{NEGLIGIBLE, wetted_faces},
    obstacle::contacts,
    surface::HEAVY,
};

/// Constante de Stefan-Boltzmann, en W/(m²·K⁴) (CODATA 2018).
pub(crate) const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// Écart de température (K) entre deux passages sous lequel la conduction est résolue. Le
/// bilan de chaleur n'en dépend pas.
const SETTLED: f64 = 1e-8;

/// Chaleur d'un liquide : fusion, conduction, parois et air au-dessus. Le solide est un
/// liquide de très grande viscosité.
#[derive(Debug, Clone, Copy)]
pub struct LiquidHeat {
    pub(crate) melting: Melting,
    /// En W/(m·K).
    conductivity: f64,
    walls: [[ThermalWall; 2]; 3],
    air: Option<Air>,
    /// Viscosité dynamique (Pa·s) selon la température (K) et la part de liquide.
    viscosity: Option<fn(f64, f64) -> f64>,
    haste: f64,
    pub(crate) boiling: Option<Boiling>,
    /// Dilatation (1/K) et température (K) où le liquide a sa masse volumique.
    expansion: Option<[f64; 2]>,
    quench: Option<Quench>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Air {
    temperature: f64,
    emissivity: f64,
    exchange: f64,
}

impl LiquidHeat {
    /// Fusion et conductivité (W/(m·K)), la même pour le solide et le liquide. Parois et
    /// surface isolantes.
    pub fn new(melting: Melting, conductivity: f64) -> Result<Self, FluidError> {
        if !(conductivity.is_finite() && conductivity >= 0.0) {
            return Err(FluidError::InvalidInput("conductivité positive ou nulle"));
        }
        Ok(Self {
            melting,
            conductivity,
            walls: [[ThermalWall::Insulated; 2]; 3],
            air: None,
            viscosity: None,
            haste: 1.0,
            boiling: None,
            expansion: None,
            quench: None,
        })
    }

    /// Parois de l'axe, du côté des petites puis des grandes coordonnées.
    pub fn with_walls(
        mut self,
        axis: usize,
        low: ThermalWall,
        high: ThermalWall,
    ) -> Result<Self, FluidError> {
        let valid = [low, high].iter().all(|wall| match wall {
            ThermalWall::Insulated => true,
            ThermalWall::Temperature(t) => t.is_finite() && *t > 0.0,
            ThermalWall::Flux(q) => q.is_finite(),
        });
        if axis > 2 || !valid {
            return Err(FluidError::InvalidInput(
                "paroi : axe de 0 à 2, valeurs finies",
            ));
        }
        self.walls[axis] = [low, high];
        Ok(self)
    }

    /// La surface rayonne avec l'émissivité `emissivity` et cède `exchange` W/(m²·K) à un
    /// air à `temperature` (K).
    pub fn with_air(
        mut self,
        temperature: f64,
        emissivity: f64,
        exchange: f64,
    ) -> Result<Self, FluidError> {
        let valid = temperature.is_finite()
            && temperature > 0.0
            && (0.0..=1.0).contains(&emissivity)
            && exchange.is_finite()
            && exchange >= 0.0;
        if !valid {
            return Err(FluidError::InvalidInput(
                "air : température strictement positive, émissivité de 0 à 1, échange positif",
            ));
        }
        self.air = Some(Air {
            temperature,
            emissivity,
            exchange,
        });
        Ok(self)
    }

    /// Viscosité dynamique (Pa·s) selon la température (K) et la part de liquide. Remplace
    /// [`crate::FreeSurfaceFlow::with_viscosity`]. Très grande, elle fige le solide.
    pub fn with_viscosity(mut self, law: fn(f64, f64) -> f64) -> Self {
        self.viscosity = Some(law);
        self
    }

    /// Fait passer la chaleur `factor` fois plus vite que le mouvement. **Ce n'est plus
    /// physique** : pour montrer en secondes ce qui prend des heures.
    pub fn with_haste(mut self, factor: f64) -> Result<Self, FluidError> {
        if !(factor.is_finite() && factor > 0.0) {
            return Err(FluidError::InvalidInput(
                "accélération strictement positive",
            ));
        }
        self.haste = factor;
        Ok(self)
    }

    /// Fait bouillir le liquide. Sa tension de surface `tension` (N/m) ne sert ici qu'à la
    /// vitesse des bulles. Les bulles allègent le liquide sans le gonfler : fraction de
    /// vapeur faible.
    pub fn with_boiling(
        mut self,
        vaporization: Vaporization,
        tension: f64,
    ) -> Result<Self, FluidError> {
        if !(tension.is_finite() && tension > 0.0) {
            return Err(FluidError::InvalidInput(
                "tension de surface strictement positive",
            ));
        }
        self.boiling = Some(Boiling {
            vaporization,
            tension,
        });
        Ok(self)
    }

    /// L'eau bout sur les corps plus chauds qu'elle, bien plus vite que par conduction. À
    /// joindre à [`Self::with_boiling`], qui fait la vapeur.
    pub fn with_quench(mut self, quench: Quench) -> Self {
        self.quench = Some(quench);
        self
    }

    /// Le liquide plus chaud que `reference` (K) est plus léger de `expansion` (1/K) par
    /// degré, et monte (Boussinesq). Son volume ne change pas.
    pub fn with_expansion(mut self, expansion: f64, reference: f64) -> Result<Self, FluidError> {
        if !(expansion.is_finite() && reference.is_finite() && reference > 0.0) {
            return Err(FluidError::InvalidInput(
                "dilatation finie, température strictement positive",
            ));
        }
        self.expansion = Some([expansion, reference]);
        Ok(self)
    }

    /// Change une paroi de l'axe `axis`, la haute si `high`.
    pub(crate) fn set_wall(&mut self, axis: usize, high: bool, wall: ThermalWall) {
        self.walls[axis][usize::from(high)] = wall;
    }
}

/// Chaleur d'un écoulement : réglages et état.
#[derive(Debug, Clone)]
pub(crate) struct Warmth {
    pub(crate) heat: LiquidHeat,
    /// Énergie massique de chaque maille, en J/kg ([`Melting::energy`]).
    pub(crate) energy: Vec<f64>,
    /// Température de la surface libre des mailles qui en ont une, sinon de la maille.
    pub(crate) skin: Vec<f64>,
    /// Chaleur reçue de l'extérieur depuis le départ, corps compris, en J.
    pub(crate) received: f64,
    /// Énergie que le liquide doit avoir, en J, quand il y a des corps ; `None` : à
    /// mesurer. Un corps qui bouge recouvre du liquide et en découvre d'autre.
    pub(crate) due: Option<f64>,
    /// Masse de vapeur de chaque maille, en kg. Elle compte encore dans celle du liquide,
    /// jusqu'à ce qu'elle en sorte.
    pub(crate) vapor: Vec<f64>,
    /// Masse de vapeur sortie depuis le départ, en kg.
    pub(crate) evaporated: f64,
}

/// Ce qui tire la température d'une maille vers une valeur fixe.
#[derive(Debug, Clone, Copy, Default)]
struct Pull {
    /// Somme des liens, en W/K.
    strength: f64,
    /// Liens fois température visée, plus les flux imposés, en W.
    target: f64,
}

impl Pull {
    fn towards(&mut self, strength: f64, temperature: f64) {
        self.strength += strength;
        self.target += strength * temperature;
    }
}

impl Warmth {
    pub(crate) fn new(
        heat: LiquidHeat,
        grid: &Grid,
        temperature: impl Fn(DVec3) -> f64,
    ) -> Result<Self, FluidError> {
        let skin: Vec<f64> = (0..grid.len())
            .map(|i| temperature(grid.cell_center(i)))
            .collect();
        if !skin.iter().all(|t| t.is_finite() && *t > 0.0) {
            return Err(FluidError::InvalidInput("température strictement positive"));
        }
        Ok(Self {
            energy: skin.iter().map(|t| heat.melting.energy(*t)).collect(),
            heat,
            skin,
            received: 0.0,
            due: None,
            vapor: vec![0.0; grid.len()],
            evaporated: 0.0,
        })
    }

    /// Allègement de chaque maille par la chaleur et les bulles, en part de son poids ;
    /// `None` si rien ne l'allège.
    pub(crate) fn lightness(&self, compute: &Compute, cell: f64) -> Option<Vec<f64>> {
        if self.heat.boiling.is_none() && self.heat.expansion.is_none() {
            return None;
        }
        Some(compute.map(self.energy.len(), |i| {
            let warm = self.heat.expansion.map_or(0.0, |[expansion, reference]| {
                expansion * (self.temperature(i) - reference)
            });
            warm + self.void(i, cell).min(MOST_VOID)
        }))
    }

    pub(crate) fn temperature(&self, i: usize) -> f64 {
        self.heat.melting.temperature(self.energy[i])
    }

    pub(crate) fn liquid_share(&self, i: usize) -> f64 {
        self.heat.melting.liquid_share(self.energy[i])
    }

    /// Viscosité dynamique de chaque maille, en Pa·s ; `constant` sans loi.
    pub(crate) fn viscosities(&self, compute: &Compute, constant: f64) -> Vec<f64> {
        compute.map(self.energy.len(), |i| match self.heat.viscosity {
            Some(law) => law(self.temperature(i), self.liquid_share(i)),
            None => constant,
        })
    }

    /// Rend au liquide la chaleur `extra` (J), répartie sur les mailles `cells` selon leur
    /// contenu, ou à défaut sur toutes. `full` : masse d'une maille pleine.
    pub(crate) fn share(
        &mut self,
        fraction: &[f64],
        open: &[f64],
        cells: &[usize],
        full: f64,
        extra: f64,
    ) {
        let all: Vec<usize>;
        let amount = |cells: &[usize]| {
            let own = |&i: &usize| fraction[i] * share_of(open, i);
            cells.iter().map(own).sum::<f64>()
        };
        let cells = if amount(cells) > NEGLIGIBLE {
            cells
        } else {
            all = (0..fraction.len())
                .filter(|&i| fraction[i] > NEGLIGIBLE)
                .collect();
            &all
        };
        let total = amount(cells);
        if total > 0.0 {
            for &i in cells.iter().filter(|&&i| fraction[i] > 0.0) {
                self.energy[i] += extra / (full * total);
            }
        }
    }

    /// Énergie massique moyenne du liquide de ces mailles ; `None` s'il n'y en a pas.
    pub(crate) fn mean(&self, fraction: &[f64], cells: impl Iterator<Item = usize>) -> Option<f64> {
        let (sum, total) = cells.fold((0.0, 0.0), |(sum, total), i| {
            (sum + fraction[i] * self.energy[i], total + fraction[i])
        });
        (total > NEGLIGIBLE).then(|| sum / total)
    }

    pub(crate) fn has_viscosity(&self) -> bool {
        self.heat.viscosity.is_some()
    }

    /// Prolonge l'énergie du liquide dans les mailles couvertes par un corps, qui la
    /// rendra en s'écartant.
    pub(crate) fn extend(&mut self, grid: &Grid, fraction: &[f64], hidden: &[Option<DVec3>]) {
        extend(&mut self.energy, grid, fraction, hidden);
    }

    /// Conduction, parois, air et corps pendant `time_step`, pour un liquide de masse
    /// volumique `density`. Implicite : aucune limite sur le pas.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn conduct(
        &mut self,
        grid: &Grid,
        compute: &Compute,
        fraction: &[f64],
        open: &[f64],
        bodies: &mut [Body],
        density: f64,
        time_step: f64,
    ) -> Result<(), FluidError> {
        const MOST_PASSES: usize = 20_000;
        let time = time_step * self.heat.haste;
        let n = grid.len();
        let volume = grid.cell_volume();
        let melting = self.heat.melting;
        let k = self.heat.conductivity;
        let touching = contacts(grid, compute, bodies, |i| grid.cell_center(i), |_| true);
        let mut owner: Vec<Option<usize>> = vec![None; n];
        for (rank, contact) in touching.iter().enumerate() {
            for &i in &contact.covers {
                owner[i] = Some(rank);
            }
        }
        let wet = |i: usize| owner[i].is_none() && fraction[i] > NEGLIGIBLE;
        let faces = compute.map_from(HEAVY, n, |i| {
            if wet(i) {
                wetted_faces(grid, fraction, i)
            } else {
                [[0.0; 2]; 3]
            }
        });
        let before: Vec<f64> = compute.map(n, |i| self.temperature(i));
        // Liens entre voisines, à la face basse, en W/K.
        let links: [Vec<f64>; 3] = std::array::from_fn(|a| {
            let own = k * volume / (grid.spacing[a] * grid.spacing[a]);
            compute.map(n, |i| match grid.neighbor(i, a, false) {
                Some(j) if !grid.is_invariant(a) && wet(i) && wet(j) => {
                    own * faces[i][a][0].min(faces[j][a][1])
                }
                _ => 0.0,
            })
        });
        // Air et parois ; puis chaque corps, à part pour lui rendre sa chaleur.
        let outside = compute.map_from(HEAVY, n, |i| {
            let mut pull = Pull::default();
            if !wet(i) {
                return (pull, before[i]);
            }
            let (mut slope, mut bare) = (DVec3::ZERO, 0.0);
            for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
                let [low, high] = faces[i][a];
                slope[a] = (low - high) / grid.spacing[a];
                for (side, own) in [low, high].into_iter().enumerate() {
                    let beside = grid.neighbor(i, a, side == 1);
                    match beside {
                        Some(j) if owner[j].is_none() => {
                            // Liquide contre du vide, juste sur la face.
                            let facing = faces[j][a][1 - side];
                            bare += (own - facing).max(0.0) / grid.spacing[a];
                        }
                        Some(_) => {}
                        None => {
                            let area = own * volume / grid.spacing[a];
                            match self.heat.walls[a][side] {
                                ThermalWall::Insulated => {}
                                ThermalWall::Temperature(t) => {
                                    pull.towards(2.0 * k * area / grid.spacing[a], t);
                                }
                                ThermalWall::Flux(q) => pull.target += q * area,
                            }
                        }
                    }
                }
            }
            // Aire de la surface libre, par m³ de maille.
            let bare = bare + slope.length();
            let mut skin = before[i];
            if let Some(air) = self.heat.air.filter(|_| bare > 0.0) {
                // De la surface au milieu du liquide de la maille.
                let depth = 0.5 * fraction[i] / bare;
                let (loss, surface) = air.exchange(before[i], k / depth);
                skin = surface;
                pull.towards(loss * bare * volume, air.temperature);
            }
            (pull, skin)
        });
        let mut contacts_of: Vec<Vec<(usize, f64)>> = vec![Vec::new(); bodies.len()];
        for (rank, contact) in touching.iter().enumerate() {
            if bodies[rank].capacity.is_none() {
                continue;
            }
            for &(i, more) in contact.ties.iter().filter(|(i, _)| wet(*i)) {
                contacts_of[rank].push((i, k * volume * more));
            }
            // Plus petit qu'une maille : conduction établie autour d'une boule, 4 π k R.
            if contact.covers.is_empty() {
                let body = &bodies[rank];
                let far = |i: usize| (grid.cell_center(i) - body.position).length_squared();
                let near = (body.cells_within(grid, 0.0).into_iter())
                    .filter(|&i| wet(i))
                    .min_by(|&i, &j| far(i).total_cmp(&far(j)));
                contacts_of[rank].extend(near.map(|i| (i, 4.0 * PI * k * body.radius())));
            }
        }
        for i in (0..n).filter(|&i| wet(i)) {
            for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
                for (side, own) in faces[i][a].into_iter().enumerate() {
                    let rank = grid.neighbor(i, a, side == 1).and_then(|j| owner[j]);
                    if let Some(rank) = rank.filter(|&r| bodies[r].capacity.is_some()) {
                        let link = k * volume / (grid.spacing[a] * grid.spacing[a]);
                        contacts_of[rank].push((i, link * own));
                    }
                }
            }
        }
        let mut pulls: Vec<Pull> = outside.iter().map(|(pull, _)| *pull).collect();
        // Puissance (W) que l'ébullition prend à chaque corps, au lieu de la conduction.
        let mut boiled = vec![0.0; bodies.len()];
        for (rank, contacts) in contacts_of.iter_mut().enumerate() {
            let (Some(quench), body) = (&self.heat.quench, &bodies[rank]) else {
                break;
            };
            let sum: f64 = contacts.iter().map(|(_, link)| link).sum();
            let (Some(capacity), true) = (body.capacity, sum > 0.0) else {
                continue;
            };
            let water = contacts
                .iter()
                .map(|&(i, link)| link * before[i])
                .sum::<f64>()
                / sum;
            let boiling = quench.boiling_temperature();
            if body.temperature <= water.max(boiling) {
                continue;
            }
            let (_, flux) = quench.surface(
                body.temperature,
                body.conductance(),
                2.0 * body.radius(),
                boiling - water,
            );
            let share = body.wet_share(grid, fraction, |i| owner[i].is_none());
            // Au plus la moitié de l'écart en un pas.
            let spare = 0.5 * capacity * (body.temperature - water.max(boiling)) / time;
            let power = (flux * body.area() * share).min(spare);
            if power > sum * (body.temperature - water) {
                for &(i, link) in &*contacts {
                    pulls[i].target += power * link / sum;
                }
                boiled[rank] = power;
                contacts.clear();
            }
        }
        let mut eases = Vec::with_capacity(bodies.len());
        // Un corps qui fond garde sa température.
        let inertia = |body: &Body, contacts: &[(usize, f64)], t: &[f64]| {
            let gain = |melting: &Melting| {
                let given = contacts
                    .iter()
                    .map(|&(i, link)| link * (t[i] - body.temperature));
                body.temperature >= melting.range()[0] && given.sum::<f64>() > 0.0
            };
            match body.capacity {
                Some(capacity) if !body.melting.as_ref().is_some_and(gain) => capacity,
                _ => f64::INFINITY,
            }
        };
        for (contacts, body) in contacts_of.iter().zip(&*bodies) {
            // Le corps se réchauffe pendant le pas : lien affaibli d'autant, qui ne le
            // fait jamais dépasser le liquide.
            let sum: f64 = contacts.iter().map(|(_, link)| link).sum();
            let eased = 1.0 / (1.0 + time * sum / inertia(body, contacts, &before));
            for &(i, link) in contacts {
                pulls[i].towards(link * eased, body.temperature);
            }
            eases.push(eased);
        }
        // Le corps prend sa place dans les mailles qu'il coupe.
        let mass = |i: usize| density * volume * fraction[i] * share_of(open, i);
        // Somme des liens, et ce que donnent des voisines aux températures `t`.
        let given = |t: &[f64], i: usize| {
            let (mut strength, mut sum) = (pulls[i].strength, pulls[i].target);
            for (a, links) in links.iter().enumerate() {
                let after = grid.neighbor(i, a, true);
                let sides = [
                    (grid.neighbor(i, a, false), links[i]),
                    (after, after.map_or(0.0, |j| links[j])),
                ];
                for (j, link) in sides {
                    if let Some(j) = j.filter(|_| link > 0.0) {
                        strength += link;
                        sum += link * t[j];
                    }
                }
            }
            [strength, sum]
        };
        let mut temperature = before;
        for pass in 0.. {
            let old = &temperature;
            let next = compute.map_from(HEAVY, n, |i| {
                if !wet(i) {
                    return old[i];
                }
                let [strength, sum] = given(old, i);
                let share = time / mass(i);
                melting.temperature(melting.balance(share * strength, self.energy[i] + share * sum))
            });
            let change = (next.iter().zip(old)).fold(0.0, |m: f64, (a, b)| m.max((a - b).abs()));
            temperature = next;
            if change < SETTLED {
                break;
            }
            if pass > MOST_PASSES || !change.is_finite() {
                return Err(FluidError::Diverged);
            }
        }
        // Les échanges de ces températures : ce que perd une maille, sa voisine le gagne.
        let t = &temperature;
        let gained = compute.map(n, |i| {
            if !wet(i) {
                return 0.0;
            }
            let [strength, sum] = given(t, i);
            time * (sum - strength * t[i])
        });
        let external = compute.sum(n, |i| time * (pulls[i].target - pulls[i].strength * t[i]));
        for (rank, ((contacts, body), eased)) in
            contacts_of.iter().zip(bodies).zip(eases).enumerate()
        {
            let start = body.temperature;
            let heat: f64 = (contacts.iter())
                .map(|&(i, link)| time * eased * link * (t[i] - start))
                .sum();
            body.warm(heat - time * boiled[rank]);
            if let Some(capacity) = body.capacity {
                body.temperature += time * body.heating / capacity;
            }
        }
        for i in (0..n).filter(|&i| wet(i)) {
            self.energy[i] += gained[i] / mass(i);
        }
        if let Some(due) = &mut self.due {
            *due += compute.sum(n, |i| gained[i]);
        }
        self.skin = outside.into_iter().map(|(_, skin)| skin).collect();
        self.received += external;
        Ok(())
    }
}

/// Plus petite part libre d'une maille qui porte de la chaleur.
const NARROWEST: f64 = 0.1;

/// Prolonge `values`, connues là où il y a du liquide, dans les mailles couvertes par un corps.
pub(crate) fn extend(values: &mut [f64], grid: &Grid, fraction: &[f64], hidden: &[Option<DVec3>]) {
    let mut known: Vec<bool> = (0..grid.len())
        .map(|i| hidden[i].is_none() && fraction[i] > NEGLIGIBLE)
        .collect();
    let mut left: Vec<usize> = (0..grid.len()).filter(|&i| hidden[i].is_some()).collect();
    loop {
        let found: Vec<(usize, f64)> = (left.iter())
            .filter_map(|&i| {
                let sources = || {
                    (0..3)
                        .filter(|&a| !grid.is_invariant(a))
                        .flat_map(|a| [false, true].map(|f| grid.neighbor(i, a, f)))
                        .flatten()
                        .filter(|&j| known[j])
                };
                let count = sources().count();
                let sum: f64 = sources().map(|j| values[j]).sum();
                (count > 0).then(|| (i, sum / count as f64))
            })
            .collect();
        if found.is_empty() {
            return;
        }
        for (i, energy) in found {
            (values[i], known[i]) = (energy, true);
        }
        left.retain(|&i| !known[i]);
    }
}

/// Part libre de la maille `i` ; `open` est vide sans corps.
pub(crate) fn share_of(open: &[f64], i: usize) -> f64 {
    open.get(i).map_or(1.0, |open| open.max(NARROWEST))
}

impl Air {
    /// Coefficient d'échange (W/(m²·K)) entre l'air et l'intérieur d'une maille à
    /// `inside`, à travers son liquide de conductance `through` (W/(m²·K)), et
    /// température de la surface.
    fn exchange(&self, inside: f64, through: f64) -> (f64, f64) {
        let film = |t: f64| {
            let square = t * t + self.temperature * self.temperature;
            self.emissivity * STEFAN_BOLTZMANN * square * (t + self.temperature) + self.exchange
        };
        // Newton sur une fonction croissante : la surface est entre l'air et l'intérieur.
        let mut surface = inside;
        for _ in 0..12 {
            let steep = 4.0 * self.emissivity * STEFAN_BOLTZMANN * surface.powi(3) + self.exchange;
            let gap = through * (surface - inside) + film(surface) * (surface - self.temperature);
            surface -= gap / (through + steep);
        }
        let own = film(surface);
        if own + through == 0.0 {
            return (0.0, surface);
        }
        (own * through / (own + through), surface)
    }
}
