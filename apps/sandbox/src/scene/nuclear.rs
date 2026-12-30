//! Fission : des pièces fissiles assez grosses et assez proches entretiennent une
//! réaction en chaîne, dans toutes les scènes ; les scènes `reacteur` (à eau) et
//! `pile` (uranium naturel et graphite) se pilotent par leurs barres. Le flux de neutrons vient de `physics-neutronics`.
//! Voir `.agents/knowledge/physics/nuclear/neutronics.md`.

use engine_core::{DVec3, SimulationError};
use physics_neutronics::{
    Cell, Core, DecayHeat, FISSION_ENERGY, Flux, Fuel, Kinetics, Medium, Nucleus, Xenon,
};
use physics_radioactivity::{Layer, Matter, air_kerma_rate};
use physics_structures::{Family, Material, PartId};

use super::radiation::{Block, Surroundings};
use super::{Drawn, Extent, Mesh, Scene, TIME_STEP, Visual};

/// Fissions par seconde nées seules (fissions spontanées, rayons cosmiques).
const SOURCE: f64 = 100.0;
/// Masse fissile (kg) sous laquelle aucun assemblage n'est critique, même dans l'eau.
const LEAST: f64 = 0.5;
/// Mailles au plus selon un axe.
const CELLS: usize = 20;
/// Marge autour du combustible, où un réflecteur compte, en m.
const MARGIN: f64 = 0.12;
/// Pas entre deux calculs du flux.
const PERIOD: u32 = 30;
/// Équivalent de dose par unité de fluence, Sv·m² : neutrons de 1 MeV et thermiques
/// (CIPR 74, 416 et 10,6 pSv·cm², relus dans la table 4 d'un rapport du CERN,
/// OSTI 20061540).
pub(super) const DOSE_FAST: f64 = 416e-16;
const DOSE_SLOW: f64 = 10.6e-16;

/// Matière fissile : sa fiche, son point d'ébullition (K) et sa dilatation (1/K).
fn fuel(name: &str) -> Option<(Fuel, f64, f64)> {
    match name {
        "URANIUM ENRICHI" => Some((Fuel::Uranium, 4404.0, 1.39e-5)),
        "PLUTONIUM" => Some((Fuel::Plutonium, 3501.0, 4.7e-5)),
        _ => None,
    }
}

/// Noyaux par m³ d'un corps de masse volumique `density` et de masse molaire `mass`.
fn nuclei(density: f64, mass: f64) -> f64 {
    density / (mass * 1.660_539e-27)
}

/// Ce qu'une matière fait aux neutrons ; `surface` : par masse de la pièce, m²/kg.
fn medium(of: &Material, surface: f64) -> Medium {
    let pure = |nucleus: Nucleus, a: f64| Medium::estimated(&[(nucleus, nuclei(of.density, a))]);
    match of.name {
        "URANIUM ENRICHI" => Medium::uranium_235().densified(of.density / 18_750.0),
        "PLUTONIUM" => Medium::plutonium_239().densified(of.density / 19_840.0),
        "URANIUM" => Medium::natural_uranium(of.density, surface),
        "GRAPHITE" => pure(Nucleus::GRAPHITE, 12.0),
        "BERYLLIUM" => pure(Nucleus::BE, 9.0),
        "CADMIUM" => pure(Nucleus::CD, 112.4),
        "PLOMB" => pure(Nucleus::PB, 207.2),
        "CUIVRE" => pure(Nucleus::CU, 63.5),
        "TUNGSTENE" => pure(Nucleus::W, 183.8),
        "ALUMINIUM" | "ALU 6061" | "ALU 2014" => pure(Nucleus::AL, 27.0),
        "SODIUM" => pure(Nucleus::NA, 23.0),
        "CARBURE DE BORE" => {
            let units = nuclei(of.density, 55.25);
            Medium::estimated(&[(Nucleus::B, 4.0 * units), (Nucleus::C, units)])
        }
        _ => match of.family {
            // Aussi riches en hydrogène que l'eau, à peu près.
            Family::Wood | Family::Plastic => Medium::water().densified(of.density / 1000.0),
            Family::Stone | Family::Glass | Family::Mineral => {
                let units = nuclei(of.density, 60.0);
                Medium::estimated(&[
                    (Nucleus::SI, units),
                    (Nucleus::O, 2.0 * units),
                    (Nucleus::H, 0.1 * units),
                ])
            }
            Family::Metal | Family::Alloy => pure(Nucleus::FE, 55.8),
        },
    }
}

/// Sections de retrait massiques mesurées, `(Z, m²/kg)` : Chapman et Storrs
/// (ORNL-1843), table 1 du rapport ANL-6443.
const REMOVAL: [(f64, f64); 16] = [
    (1.0, 0.0598),
    (3.0, 0.008_76),
    (4.0, 0.007_15),
    (5.0, 0.0054),
    (6.0, 0.003_61),
    (8.0, 0.003_46),
    (13.0, 0.002_92),
    (26.0, 0.002_14),
    (28.0, 0.001_94),
    (29.0, 0.001_93),
    (40.0, 0.001_56),
    (74.0, 0.001_03),
    (82.0, 0.001_03),
    (83.0, 0.001_01),
    (90.0, 0.000_94),
    (92.0, 0.000_91),
];

/// Section de retrait des neutrons rapides, m⁻¹. Entre deux éléments mesurés,
/// interpolation logarithmique en `Z`.
pub(super) fn removal(matter: Matter, density: f64) -> f64 {
    match matter {
        // Mesure sur l'eau, puis béton ordinaire du même rapport ANL-6443.
        Matter::Water => 10.3 * density / 1000.0,
        Matter::Concrete | Matter::Borosilicate => 8.5 * density / 2330.0,
        Matter::Air => 0.0,
        Matter::Element(z) => {
            let z = f64::from(z.clamp(1, 92));
            let next = REMOVAL.partition_point(|&(at, _)| at < z).max(1);
            let ((low, a), (high, b)) = (REMOVAL[next - 1], REMOVAL[next]);
            let share = (z / low).ln() / (high / low).ln();
            a * (b / a).powf(share) * density
        }
    }
}

/// Une réaction en chaîne et la chaleur du combustible.
pub(super) struct Chain {
    fuel: Fuel,
    pub kinetics: Kinetics,
    decay: DecayHeat,
    /// Température du combustible, et celle à laquelle il a eu le temps de se
    /// dilater, K.
    pub temperature: f64,
    expanded: f64,
    /// Puissance du dernier pas, W.
    pub power: f64,
}

/// Ce qu'un pas de la réaction demande.
pub(super) struct Setting {
    /// Réactivité à froid.
    pub rho: f64,
    pub generation: f64,
    /// Réactivité perdue par kelvin.
    pub feedback: f64,
    /// Capacité calorifique, J/K, et échange avec l'extérieur, W/K.
    pub capacity: f64,
    pub cooling: f64,
    /// Temps de la dilatation : la taille sur la vitesse du son, s.
    pub swelling: f64,
    /// Température au-delà de laquelle le combustible se vaporise, K.
    pub limit: f64,
}

pub(super) const AMBIENT: f64 = 293.0;

impl Chain {
    pub fn new(fuel: Fuel) -> Self {
        Self {
            fuel,
            kinetics: Kinetics::new(fuel),
            decay: DecayHeat::default(),
            temperature: AMBIENT,
            expanded: AMBIENT,
            power: 0.0,
        }
    }

    /// Avance de `time` s. Rend les fissions, et vrai si le combustible se vaporise.
    pub fn advance(&mut self, setting: &Setting, time: f64) -> (f64, bool) {
        let beta = self.fuel.delayed();
        // Au-delà du prompt critique, la puissance et la dilatation se suivent de
        // près : le pas est coupé.
        let excess = setting.rho - beta;
        let slice = if excess > 0.0 {
            (0.5 * setting.generation / excess)
                .max(time / 20_000.0)
                .min(time)
        } else {
            time
        };
        let mut left = time;
        let mut fissions = 0.0;
        let mut gone = false;
        while left > 1e-12 && !gone {
            let h = slice.min(left);
            let rho = setting.rho - setting.feedback * (self.expanded - AMBIENT);
            let born = (self.kinetics).advance(rho, setting.generation, SOURCE, h);
            let prompt = born * FISSION_ENERGY * 0.935;
            let late = self.decay.advance(born * FISSION_ENERGY, h) * h;
            let lost = setting.cooling * (self.temperature - AMBIENT) * h;
            self.temperature =
                (self.temperature + (prompt + late - lost) / setting.capacity).max(AMBIENT);
            let follow = 1.0 - (-h / setting.swelling).exp();
            self.expanded += follow * (self.temperature - self.expanded);
            fissions += born;
            gone = self.temperature > setting.limit;
            left -= h;
        }
        self.power = fissions * FISSION_ENERGY / time;
        (fissions, gone)
    }
}

/// Le flux calculé pour les pièces fissiles présentes.
struct Assembly {
    flux: Flux,
    ids: Vec<PartId>,
    /// Centre des fissions.
    center: DVec3,
    radius: f64,
    mass: f64,
    expansion: f64,
    boiling: f64,
    /// Flux lent moyen de chaque pièce baignée par les neutrons, par fission.
    bathed: Vec<(PartId, f64)>,
}

/// Les pièces fissiles de la scène.
#[derive(Default)]
pub(super) struct Criticality {
    assembly: Option<Assembly>,
    chain: Option<Chain>,
    /// Empreinte de la géométrie du dernier calcul.
    seen: u64,
    count: u32,
    /// Un accident a eu lieu.
    accident: bool,
}

impl Criticality {
    pub fn lines(&self) -> Vec<String> {
        let (Some(a), Some(chain)) = (&self.assembly, &self.chain) else {
            let text = "ACCIDENT DE CRITICITE".to_string();
            return Vec::from_iter(self.accident.then_some(text));
        };
        let line = format!(
            "FISSION: K = {:.3}   {:.2e} W   COMBUSTIBLE {:.0} K",
            a.flux.k, chain.power, chain.temperature
        );
        vec![line.to_uppercase()]
    }
}

/// Flux des pièces `fissile` entourées des autres.
fn assemble(
    surroundings: &Surroundings,
    fissile: &[(PartId, &'static Material, f64)],
) -> Option<Assembly> {
    let spans: Vec<(DVec3, DVec3)> = (fissile.iter())
        .filter_map(|(id, ..)| surroundings.blocks.get(id).map(Block::span))
        .collect();
    let low = spans.iter().fold(DVec3::INFINITY, |a, s| a.min(s.0)) - MARGIN;
    let high = spans.iter().fold(DVec3::NEG_INFINITY, |a, s| a.max(s.1)) + MARGIN;
    let size = high - low;
    if !size.is_finite() {
        return None;
    }
    let side = (size.max_element() / CELLS as f64).max(0.005);
    let cells: [usize; 3] = std::array::from_fn(|a| ((size[a] / side).ceil() as usize).max(1));
    // La maille dans chaque pièce, puis le milieu : `(pièce, normale)`.
    let near: Vec<(&PartId, &Block)> = (surroundings.blocks.iter())
        .filter(|(_, b)| {
            let (l, h) = b.span();
            l.cmple(high).all() && h.cmpge(low).all()
        })
        .collect();
    let [nx, ny, nz] = cells;
    let mut owners: Vec<Option<(usize, [f64; 3])>> = vec![None; nx * ny * nz];
    for (i, owner) in owners.iter_mut().enumerate() {
        let at = [i % nx, i / nx % ny, i / (nx * ny)];
        let point = low + DVec3::from(at.map(|a| (a as f64 + 0.5) * side));
        *owner = (near.iter().enumerate())
            .find_map(|(n, (_, block))| Some((n, block.normal_at(point)?)));
        // Un bassin d'eau baigne le reste.
        if owner.is_none()
            && surroundings
                .water
                .as_ref()
                .is_some_and(|w| w.normal_at(point).is_some())
        {
            *owner = Some((near.len(), [0.0; 3]));
        }
    }
    let media: Vec<Medium> = (near.iter().enumerate())
        .map(|(n, (id, block))| {
            let found = fissile.iter().find(|f| f.0 == **id);
            match found {
                // La masse est gardée malgré les escaliers de la grille.
                Some(&(_, of, mass)) => {
                    let filled =
                        owners.iter().flatten().filter(|o| o.0 == n).count() as f64 * side.powi(3);
                    let ratio = mass / of.density / filled.max(f64::MIN_POSITIVE);
                    medium(of, 0.0).densified(if filled > 0.0 { ratio } else { 1.0 })
                }
                None => {
                    let (low, high) = block.span();
                    let mass = block.of.density * (high - low).element_product();
                    medium(block.of, block.area() / mass.max(1e-9))
                }
            }
        })
        .chain([Medium::water()])
        .collect();
    let mut core = Core::new(cells, side, media);
    for (cell, owner) in core.cells.iter_mut().zip(&owners) {
        *cell = owner.map(|(medium, normal)| Cell { medium, normal });
    }
    let flux = core.solve(None)?;
    let mut center = DVec3::ZERO;
    for (i, share) in flux.fissions.iter().enumerate() {
        let at = [i % nx, i / nx % ny, i / (nx * ny)];
        center += *share * (low + DVec3::from(at.map(|a| (a as f64 + 0.5) * side)));
    }
    let mass: f64 = fissile.iter().map(|f| f.2).sum();
    let volume: f64 = fissile.iter().map(|f| f.2 / f.1.density).sum();
    let (_, boiling, expansion) = fuel(fissile[0].1.name)?;
    let mut sums = vec![(0.0, 0_u32); near.len()];
    for (i, owner) in owners.iter().enumerate() {
        if let Some(sum) = owner.and_then(|o| sums.get_mut(o.0)) {
            sum.0 += flux.flux[1][i];
            sum.1 += 1;
        }
    }
    let bathed = (near.iter().zip(sums))
        .filter(|(_, (_, count))| *count > 0)
        .map(|((id, _), (sum, count))| (**id, sum / f64::from(count)))
        .collect();
    Some(Assembly {
        bathed,
        flux,
        ids: fissile.iter().map(|f| f.0).collect(),
        center,
        radius: (volume * 0.75 / std::f64::consts::PI).cbrt(),
        mass,
        expansion,
        boiling,
    })
}

/// Équivalent de dose à `eye` d'une fission en `from`, Sv : neutrons qui fuient et
/// photons prompts (environ 7 MeV, en photons de 1 MeV), à travers les écrans.
pub(super) fn dose_per_fission(
    surroundings: &Surroundings,
    skip: &[PartId],
    from: DVec3,
    eye: DVec3,
    leakage: [f64; 2],
) -> f64 {
    let distance = from.distance(eye).max(0.05);
    let layers: Vec<Layer> = surroundings.layers(from, eye, skip);
    let neutrons = leakage[0] * DOSE_FAST + leakage[1] * DOSE_SLOW;
    let through: f64 = (layers.iter())
        .map(|l| removal(l.matter, l.density) * l.thickness)
        .sum();
    let gamma = air_kerma_rate(&[(1000.0, 7.0)], distance, &layers);
    neutrons * (-through).exp() / (4.0 * std::f64::consts::PI * distance * distance) + gamma
}

impl Scene {
    /// Fait vivre la réaction en chaîne des pièces fissiles.
    pub(super) fn fission(&mut self) -> Result<(), SimulationError> {
        let fissile: Vec<(PartId, &'static Material, f64)> = (self.objects.iter())
            .filter_map(|(&id, object)| {
                let of = object.visual.material?;
                fuel(of.name)?;
                Some((id, of, object.mass))
            })
            .collect();
        let mass: f64 = fissile.iter().map(|f| f.2).sum();
        if mass < LEAST {
            self.criticality = Criticality {
                accident: self.criticality.accident,
                ..Criticality::default()
            };
            return Ok(());
        }
        if self.criticality.count.is_multiple_of(PERIOD) {
            let print = self.geometry(&fissile);
            if print != self.criticality.seen {
                self.criticality.seen = print;
                let surroundings = self.surroundings();
                self.criticality.assembly = assemble(&surroundings, &fissile);
            }
        }
        self.criticality.count += 1;
        let Some(a) = &self.criticality.assembly else {
            return Ok(());
        };
        let fuel = fuel(fissile[0].1.name).expect("pièce fissile").0;
        let chain = self
            .criticality
            .chain
            .get_or_insert_with(|| Chain::new(fuel));
        let leak = (1.0 - a.flux.k / 2.3).clamp(0.05, 1.0);
        let wet = self.tank.is_some();
        let area = 4.0 * std::f64::consts::PI * a.radius * a.radius;
        let setting = Setting {
            rho: (a.flux.k - 1.0) / a.flux.k,
            generation: a.flux.generation,
            // Le combustible chaud se dilate : les neutrons fuient plus.
            feedback: 4.0 * a.expansion * leak,
            capacity: 120.0 * a.mass + 1e-6,
            cooling: if wet { 1000.0 } else { 10.0 } * area,
            swelling: a.radius / 3000.0,
            limit: a.boiling,
        };
        let (fissions, gone) = chain.advance(&setting, TIME_STEP);
        let excess = 120.0 * a.mass * (chain.temperature - AMBIENT);
        let power = chain.power;
        let (center, radius, ids, leakage) = (a.center, a.radius, a.ids.clone(), a.flux.leakage);
        for &(id, flux) in &a.bathed {
            if let Some(object) = self.objects.get(&id)
                && let Some(of) = object.visual.material
            {
                self.radiation
                    .activate(id, of.name, object.mass, flux * fissions);
            }
        }
        if fissions * FISSION_ENERGY > 1e-6 {
            let surroundings = self.surroundings();
            let per = dose_per_fission(&surroundings, &ids, center, self.target, leakage);
            self.radiation
                .expose(per * fissions, per * fissions / TIME_STEP);
            // La puissance chauffe les pièces, qui rougissent et fondent.
            if power * TIME_STEP > 1.0 {
                for &id in &ids {
                    self.warm(id, power * TIME_STEP / ids.len() as f64);
                }
            }
        }
        if gone {
            for id in ids {
                if self.objects.contains_key(&id) {
                    self.remove_part(id)?;
                }
            }
            self.criticality = Criticality {
                accident: true,
                ..Criticality::default()
            };
            self.release(center, (radius.max(0.19), excess.min(2e8)), Extent::LARGE)?;
        }
        Ok(())
    }

    /// Empreinte de ce que les neutrons voient : positions au demi-centimètre.
    fn geometry(&self, fissile: &[(PartId, &'static Material, f64)]) -> u64 {
        let mut centers = Vec::new();
        for (id, ..) in fissile {
            centers.extend(self.placed(*id).map(|p| p.0));
        }
        let mut print = 0xcbf2_9ce4_8422_2325_u64;
        for &id in self.objects.keys() {
            let Some((position, turn)) = self.placed(id) else {
                continue;
            };
            if !centers.iter().any(|c| c.distance(position) < 1.0) {
                continue;
            }
            let values = [position.x, position.y, position.z, turn.x, turn.y, turn.z];
            let words = values.map(|v| (v * 200.0).round() as i64 as u64);
            for word in words
                .into_iter()
                .chain([self.objects[&id].mass.to_bits() >> 40])
            {
                print = (print ^ word).wrapping_mul(0x100_0000_01b3);
            }
        }
        print
    }
}

/// Un cœur de démonstration : une grille cubique, un combustible au centre, un
/// réflecteur autour et des barres de cadmium qui descendent.
struct Design {
    /// Côté d'une maille, m ; mailles par axe ; première maille du combustible et
    /// nombre de mailles de combustible.
    side: f64,
    grid: usize,
    first: usize,
    fuel: usize,
    rods: &'static [[usize; 2]],
    /// Réactivité perdue par kelvin.
    feedback: f64,
    /// Capacité calorifique du combustible et du modérateur, J/K ; refroidissement,
    /// W/K ; température à ne pas dépasser, K.
    capacity: f64,
    cooling: f64,
    hottest: f64,
    /// Ce qui est entre le cœur et le joueur.
    screen: (Matter, f64, f64),
}

/// Cœur à eau de la scène `reacteur`, dans une piscine.
const WATER: Design = Design {
    side: 0.02,
    grid: 18,
    first: 4,
    fuel: 10,
    rods: &[
        [6, 6],
        [9, 6],
        [11, 6],
        [6, 9],
        [9, 9],
        [11, 9],
        [6, 11],
        [9, 11],
        [11, 11],
    ],
    // Environ −15 pcm/K (ordre de grandeur usuel, rappelé de mémoire).
    feedback: 1.5e-4,
    // 20 cm d'eau de côté.
    capacity: 4180.0 * 1000.0 * 0.008,
    cooling: 400.0,
    // L'eau bout à 373 K : la vapeur n'est pas suivie.
    hottest: 373.0,
    screen: (Matter::Water, 1000.0, 2.0),
};

/// Pile de la scène `pile` : billes d'uranium naturel dans du graphite, à la manière
/// de la première pile de Chicago (1942), derrière un mur de béton.
const GRAPHITE: Design = Design {
    side: 0.22,
    grid: 16,
    first: 2,
    fuel: 12,
    rods: &[[5, 5], [10, 5], [5, 10], [10, 10], [7, 8]],
    // Ordre de grandeur rappelé de mémoire.
    feedback: 3e-5,
    // 80 t de graphite et d'uranium.
    capacity: 6e7,
    cooling: 2000.0,
    // L'uranium fond à 1405 K.
    hottest: 1405.0,
    screen: (Matter::Concrete, 2300.0, 1.5),
};

/// Côté d'une boule du dessin, et centre du dessin.
const SHOWN: f64 = 0.36;
const CENTER: DVec3 = DVec3::new(0.0, 0.0, 0.5);
const PACES: [f64; 5] = [1.0, 10.0, 60.0, 600.0, 3600.0];

pub(super) struct Reactor {
    design: &'static Design,
    /// Enfoncement des barres, en vingtièmes.
    rods: i32,
    pace: usize,
    flux: Option<Flux>,
    solved: i32,
    chain: Chain,
    xenon: Xenon,
}

impl Reactor {
    pub fn water() -> Self {
        Self::with(&WATER)
    }

    pub fn graphite() -> Self {
        Self::with(&GRAPHITE)
    }

    fn with(design: &'static Design) -> Self {
        Self {
            design,
            rods: 20,
            pace: 1,
            flux: None,
            solved: -1,
            chain: Chain::new(Fuel::Uranium),
            xenon: Xenon::default(),
        }
    }

    pub fn adjust(&mut self, next: i32, faster: i32) {
        self.rods = (self.rods + next).clamp(0, 20);
        self.pace = (self.pace as i32 + faster).clamp(0, PACES.len() as i32 - 1) as usize;
    }

    /// Accélération du temps.
    pub(super) fn pace(&self) -> f64 {
        PACES[self.pace]
    }

    fn graphite_pile(&self) -> bool {
        self.design.side > 0.1
    }

    fn solve(&mut self) {
        let design = self.design;
        let insertion = f64::from(self.rods) / 20.0;
        let cadmium = Medium::estimated(&[(Nucleus::CD, nuclei(8650.0, 112.4))]);
        let media = if self.graphite_pile() {
            let graphite = Medium::estimated(&[(Nucleus::GRAPHITE, nuclei(1700.0, 12.0))]);
            // Billes de 6 cm : une pour 60 fois leur volume de graphite.
            let metal = Medium::natural_uranium(18_900.0, 6.0 / (0.06 * 18_900.0));
            let lattice = Medium::mixed(metal.shielded(0.03), graphite, 1.0 / 61.0);
            // Une barre n'occupe qu'un peu de sa grosse maille.
            vec![lattice, graphite, Medium::mixed(cadmium, lattice, 0.001)]
        } else {
            vec![Medium::water_core(), Medium::water(), cadmium]
        };
        let grid = design.grid;
        let mut core = Core::new([grid; 3], design.side, media);
        let inside = |a: usize| (design.first..design.first + design.fuel).contains(&a);
        for (i, cell) in core.cells.iter_mut().enumerate() {
            let [x, y, z] = [i % grid, i / grid % grid, i / (grid * grid)];
            let fuel = inside(x) && inside(y) && inside(z);
            let depth = (grid - z) as f64 - 0.5;
            let rod = design.rods.contains(&[x, y])
                && depth < design.first as f64 + insertion * design.fuel as f64;
            *cell = Some(Cell {
                medium: if rod { 2 } else { usize::from(!fuel) },
                normal: [1.0; 3],
            });
        }
        self.flux = core.solve(self.flux.as_ref());
        self.solved = self.rods;
    }

    /// Flux lent moyen dans le combustible, par fission et par seconde.
    fn flux_per_fission(&self) -> f64 {
        let Some(flux) = &self.flux else {
            return 0.0;
        };
        let Design {
            grid, first, fuel, ..
        } = *self.design;
        let span = first..first + fuel;
        let mut sum = 0.0;
        for z in span.clone() {
            for y in span.clone() {
                for x in span.clone() {
                    sum += flux.flux[1][x + grid * (y + grid * z)];
                }
            }
        }
        sum / (fuel * fuel * fuel) as f64
    }

    /// Réactivité : ce que disent les neutrons, moins la chaleur et le xénon.
    fn reactivity(&self) -> f64 {
        let k = self.flux.as_ref().map_or(1.0, |f| f.k);
        (k - 1.0) / k
            - self.design.feedback * (self.chain.temperature - AMBIENT)
            - self.xenon.worth(self.flux_per_fission())
    }

    /// Avance d'un pas de jeu ; rend les fissions.
    pub fn step(&mut self) -> f64 {
        if self.solved != self.rods {
            self.solve();
        }
        let Some(flux) = &self.flux else {
            return 0.0;
        };
        let time = TIME_STEP * PACES[self.pace];
        let setting = Setting {
            rho: (flux.k - 1.0) / flux.k - self.xenon.worth(self.flux_per_fission()),
            generation: flux.generation,
            feedback: self.design.feedback,
            capacity: self.design.capacity,
            cooling: self.design.cooling,
            swelling: 0.1,
            limit: f64::INFINITY,
        };
        let (fissions, _) = self.chain.advance(&setting, time);
        self.chain.temperature = self.chain.temperature.min(self.design.hottest);
        let rate = fissions / time;
        self.xenon
            .advance(rate, rate * self.flux_per_fission(), time);
        fissions
    }

    pub fn lines(&self) -> Vec<String> {
        let Some(flux) = &self.flux else {
            return Vec::new();
        };
        let rho = self.reactivity();
        let state = match rho {
            r if r > 0.0065 => "PROMPT CRITIQUE",
            r if r > 1e-4 => "SURCRITIQUE",
            r if r > -1e-4 => "CRITIQUE",
            _ => "SOUS-CRITIQUE",
        };
        let coolant = if self.graphite_pile() {
            "GRAPHITE"
        } else {
            "EAU"
        };
        let power = format!(
            "PUISSANCE: {:.2e} W   {coolant}: {:.0} K",
            self.chain.power, self.chain.temperature
        );
        let mut lines = vec![
            format!(
                "BARRES ENFONCEES A {} %   (FLECHES GAUCHE ET DROITE)",
                5 * self.rods
            ),
            format!("TEMPS X {}   (FLECHES HAUT ET BAS)", PACES[self.pace]),
            format!(
                "K = {:.4}   REACTIVITE {:.0} PCM   {state}",
                flux.k,
                (1e5 * rho).round() + 0.0
            ),
            power.to_uppercase(),
            format!(
                "XENON: -{:.0} PCM",
                1e5 * self.xenon.worth(self.flux_per_fission())
            ),
        ];
        if self.chain.temperature >= self.design.hottest - 1.0 {
            lines.push(if self.graphite_pile() {
                "L URANIUM FOND : ENFONCEZ LES BARRES".into()
            } else {
                "L EAU BOUT : IL FAUT ENFONCER LES BARRES".into()
            });
        }
        lines
    }

    /// Le flux lent dans le plan médian, et les barres, à l'échelle d'une maquette.
    pub fn drawn(&self) -> Vec<Drawn> {
        let Some(flux) = &self.flux else {
            return Vec::new();
        };
        let Design {
            grid,
            first,
            fuel,
            rods,
            ..
        } = *self.design;
        let side = SHOWN / grid as f64;
        let ball = |position: DVec3, scale: f64, color: [f32; 3]| Drawn {
            position,
            orientation: engine_core::DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Sphere,
                scale: DVec3::splat(scale),
                color,
                opacity: 1.0,
                material: None,
            },
        };
        let at = |x: usize, y: usize| {
            let from = |a: usize| (a as f64 + 0.5 - 0.5 * grid as f64) * side;
            CENTER + DVec3::new(from(x), from(y), 0.0)
        };
        let layer = grid / 2 * grid * grid;
        let peak = flux.flux[1][layer..layer + grid * grid]
            .iter()
            .fold(f64::MIN_POSITIVE, |a, &b| a.max(b));
        // Plus le cœur est puissant, plus il luit (Tcherenkov).
        let glow = ((self.chain.power.max(1.0).log10() - 1.0) / 5.0).clamp(0.0, 1.0) as f32;
        let mut all = Vec::new();
        for y in 0..grid {
            for x in 0..grid {
                let share = (flux.flux[1][layer + y * grid + x] / peak) as f32;
                let color = [
                    share * (0.4 + 0.6 * (1.0 - glow)),
                    0.15 + 0.5 * share * glow,
                    0.25 + 0.75 * share.max(glow),
                ];
                all.push(ball(at(x, y), 0.8 * side, color));
            }
        }
        for &[x, y] in rods {
            let top = 0.5 * grid as f64 - first as f64;
            let depth = f64::from(self.rods) / 20.0 * fuel as f64;
            for k in 0..fuel {
                let height = (top - depth + k as f64 + 0.5) * side;
                all.push(ball(
                    at(x, y) + DVec3::Z * height,
                    0.9 * side,
                    [0.35, 0.35, 0.4],
                ));
            }
        }
        all
    }

    #[cfg(test)]
    pub fn state(&self) -> (f64, f64) {
        (self.flux.as_ref().map_or(0.0, |f| f.k), self.chain.power)
    }
}

impl Scene {
    /// Le cœur des scènes `reacteur` et `pile`, et la dose qu'il donne à travers son
    /// écran.
    pub(super) fn run_reactor(&mut self) {
        let eye = self.target;
        let Some(reactor) = &mut self.reactor else {
            return;
        };
        let fissions = reactor.step();
        let leakage = reactor.flux.as_ref().map_or([0.0; 2], |f| f.leakage);
        let (matter, density, thickness) = reactor.design.screen;
        let distance = CENTER.distance(eye).max(0.3);
        let screen = [Layer {
            matter,
            density,
            thickness,
        }];
        let neutrons = (leakage[0] * DOSE_FAST + leakage[1] * DOSE_SLOW)
            * (-removal(matter, density) * thickness).exp()
            / (4.0 * std::f64::consts::PI * distance * distance);
        let gamma = air_kerma_rate(&[(1000.0, 7.0)], distance, &screen);
        let dose = (neutrons + gamma) * fissions;
        self.radiation.expose(dose, dose / TIME_STEP);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::Form;
    use crate::scene::{Kind, Spawn, decor, material};

    fn run(scene: &mut Scene, steps: u32) {
        (0..steps).for_each(|_| scene.step().unwrap());
    }

    fn ball(scene: &mut Scene, name: &str, diameter: f64) {
        let of = material(name);
        let at = DVec3::new(2.0, 0.0, 0.5 * diameter);
        let size = DVec3::splat(diameter);
        let spawn = decor(at, Form::Sphere, size, of.color).unwrap();
        let spawn = Spawn {
            material: of,
            mass: of.density * std::f64::consts::PI / 6.0 * diameter.powi(3),
            ..spawn
        };
        scene.add(spawn, &[]).unwrap();
    }

    /// Une boule de plutonium de 8 cm reste sage ; une de 14 cm, bien au-delà du
    /// rayon critique, explose.
    #[test]
    fn too_much_plutonium_in_one_piece_runs_away() {
        let mut small = Scene::new(Kind::Radioactivity).unwrap();
        ball(&mut small, "PLUTONIUM", 0.08);
        run(&mut small, 120);
        let k = small.criticality.assembly.as_ref().unwrap().flux.k;
        assert!((0.6..0.95).contains(&k), "{k}");
        assert!(!small.criticality.accident);

        let mut large = Scene::new(Kind::Radioactivity).unwrap();
        ball(&mut large, "PLUTONIUM", 0.14);
        let before = large.objects.len();
        run(&mut large, 240);
        assert!(large.criticality.accident);
        assert!(large.objects.len() < before + 1);
        assert!(large.radiation.dose() > 1e-3, "{}", large.radiation.dose());
    }

    #[test]
    fn natural_uranium_never_runs_away() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        ball(&mut scene, "URANIUM", 0.3);
        run(&mut scene, 30);
        assert!(scene.criticality.assembly.is_none());
        assert_eq!(scene.broken, None);
    }

    #[test]
    fn withdrawing_the_rods_starts_the_reactor() {
        let mut scene = Scene::new(Kind::Reactor).unwrap();
        run(&mut scene, 2);
        let (held, _) = scene.reactor.as_ref().unwrap().state();
        println!("barres enfoncées : k = {held}");
        assert!((0.8..0.99).contains(&held), "{held}");
        scene.adjust(-20, 0);
        run(&mut scene, 2);
        let (free, early) = scene.reactor.as_ref().unwrap().state();
        println!("barres sorties : k = {free}");
        assert!((1.003..1.04).contains(&free), "{free}");
        // Dix minutes par seconde : la puissance monte, puis l'eau chaude la retient.
        scene.adjust(0, 2);
        run(&mut scene, 1200);
        let (_, late) = scene.reactor.as_ref().unwrap().state();
        println!(
            "{early} W puis {late} W ; {:?}",
            scene.reactor.as_ref().unwrap().lines()
        );
        assert!(
            late > 100.0 * early.max(1e-9) && late < 1e7,
            "{early} {late}"
        );
    }

    #[test]
    fn the_graphite_pile_goes_critical_when_its_rods_come_out() {
        let mut scene = Scene::new(Kind::Chicago).unwrap();
        run(&mut scene, 2);
        let (held, _) = scene.reactor.as_ref().unwrap().state();
        scene.adjust(-20, 0);
        run(&mut scene, 2);
        let (free, _) = scene.reactor.as_ref().unwrap().state();
        println!("pile : k = {held} barres enfoncées, {free} sorties");
        assert!(held < 0.995, "{held}");
        assert!((1.002..1.05).contains(&free), "{free}");
    }

    #[test]
    fn neutrons_make_pieces_radioactive() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        ball(&mut scene, "PLUTONIUM", 0.14);
        let of = material("OR");
        let spawn = decor(
            DVec3::new(2.13, 0.0, 0.02),
            Form::Block,
            DVec3::splat(0.03),
            of.color,
        )
        .unwrap();
        let spawn = Spawn {
            material: of,
            mass: of.density * 27e-6,
            ..spawn
        };
        scene.add(spawn, &[]).unwrap();
        let gold = *scene.objects.keys().next_back().unwrap();
        run(&mut scene, 600);
        let activity = scene.radiation.activity(gold);
        println!("or activé : {activity:.3e} Bq");
        assert!(activity > 1.0, "{activity}");
    }

    #[test]
    #[ignore = "mesure du coût, à lancer en release"]
    fn flux_cost() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        ball(&mut scene, "PLUTONIUM", 0.08);
        let start = std::time::Instant::now();
        scene.step().unwrap();
        println!(
            "premier pas avec le flux : {:.1} ms",
            start.elapsed().as_secs_f64() * 1e3
        );
        for (name, kind) in [("reacteur", Kind::Reactor), ("chicago", Kind::Chicago)] {
            let mut scene = Scene::new(kind).unwrap();
            let start = std::time::Instant::now();
            scene.step().unwrap();
            println!("{name} : {:.1} ms", start.elapsed().as_secs_f64() * 1e3);
        }
    }
}
