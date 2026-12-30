//! L'air et l'eau enfermés dans ce que le joueur construit : chauffés par les parois, ils
//! les poussent, l'eau bout, et le gaz fuit par les fentes. Voir `.agents/knowledge/physics/thermodynamics/enclosed-gas.md`.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine_core::{BodyId, DQuat, DVec3};
use physics_coupling::{Cavity, Enclosure, SEAL, Slit, Trace, Wall};
use physics_structures::PartId;
use physics_thermal::{
    EnclosedGas, GasState, HeatedWall, IdealGas, Outside, SteamVessel, ThermalError,
};

use super::{
    Drawn, FINE, GRAVITY, Mesh, POCKET, Scene, TIME_STEP, Visual, bounds, burst, fire::Fires,
    flood::Flood,
};

/// L'air du dehors.
const AIR: Outside = Outside {
    pressure: 101_325.0,
    temperature: 293.15,
};
/// Mailles pour chercher un volume (m), dans l'ordre d'essai : la plus fine trouve les
/// petits, les grosses les pièces d'habitation. Puis, pour le suivre : mailles par côté, et
/// bornes.
const SEARCHED: [f64; 4] = [0.05, 0.025, 0.1, 0.2];
const ACROSS: f64 = 16.0;
const SIDES: [f64; 2] = [0.01, 0.08];
/// Échange entre l'air et une paroi, en W/(m²·K) : ordre de grandeur de la convection
/// naturelle.
const EXCHANGE: f64 = 10.0;
/// Côté des morceaux de paroi où la poussée est sommée, en m.
const PATCH: f64 = 0.2;
/// Eau à 20 °C, en kg/m³ ; volume (m³) sous lequel elle est négligée.
const WATER: f64 = 998.0;
const DAMP: f64 = 1e-6;
/// L'eau d'un volume ouvert ne garde pas plus que cette température (K).
const OPEN: f64 = 372.0;
/// Surpression (Pa) à partir de laquelle un volume qui s'ouvre d'un coup souffle.
const BURSTS: f64 = 20e3;
/// Le plus raide que le gaz puisse être sous une pièce libre, en `(ω dt)²` : au-delà de 4, le
/// pas ne suivrait plus ses rebonds.
const STIFF: f64 = 1.5;
/// Joint supposé : serrage à vide (Pa), auquel la surpression s'ajoute, et frottement, du haut
/// de la fourchette du PTFE (0,05 à 0,1).
const SQUEEZE: f64 = 1e5;
const RUBS: f64 = 0.1;
/// Vitesse (m/s) sous laquelle un joint ne frotte pas, pour laisser les pièces dormir.
const CREEP: f64 = 1e-4;
/// Eau (m³) qui a fui avant d'être rendue au monde.
const DRIBBLE: f64 = 2e-4;
/// Surpression sous laquelle les pièces ne sont pas poussées, pour les laisser dormir (Pa).
const FAINT: f64 = 1.0;
/// Pas entre deux recherches d'un volume qui s'est ouvert, et nombre d'essais.
const PAUSE: u32 = 30;
const TRIES: u32 = 40;

/// Pièce qui peut fermer un volume.
struct Side {
    id: PartId,
    wall: Wall,
    /// Corps qui la porte ; `None` : ancrée.
    body: Option<Carrier>,
}

#[derive(Clone, Copy)]
struct Carrier {
    id: BodyId,
    mass: f64,
    position: DVec3,
    velocity: DVec3,
    spin: DVec3,
}

impl Side {
    /// Vitesse de la pièce en `x`, en m/s.
    fn velocity(&self, x: DVec3) -> DVec3 {
        (self.body).map_or(DVec3::ZERO, |b| b.velocity + b.spin.cross(x - b.position))
    }
}

/// Ce qu'un volume contient.
enum Content {
    Dry(EnclosedGas),
    Wet(Box<SteamVessel>),
}

/// Où mène une fente.
#[derive(Clone, Copy, PartialEq)]
enum Exit {
    /// Nulle part : le jeu sous un objet du dedans.
    Blind,
    /// Dehors, en ce point s'il est libre.
    World(Option<DVec3>),
    /// Dans le volume de ce numéro.
    Chamber(u64),
}

/// Comment un volume a changé d'un pas au suivant.
enum Change {
    /// Ses parois ont glissé, ou n'ont pas bougé.
    Smooth,
    /// Il a gagné ou perdu d'un coup une grande part de sa place ; ses points d'avant.
    Jump(Vec<DVec3>),
    Opened,
}

struct Chamber {
    /// Numéro, jamais repris.
    id: u64,
    content: Content,
    /// Trouvé à ce pas : son eau est encore dans la nappe.
    fresh: bool,
    /// Température (K) de l'eau qu'il y prendra.
    warm: f64,
    cavity: Cavity,
    /// Volume présent : celui de la mesure, plus ce que ses parois ont balayé depuis.
    volume: f64,
    /// Pas depuis la mesure.
    age: u32,
    /// Coins du volume.
    span: [DVec3; 2],
    /// Pièces de ses parois, et leur place quand il a été mesuré.
    placed: Vec<(PartId, Wall)>,
    /// Fente par laquelle le gaz est sorti au dernier pas, en m².
    leak: f64,
    /// Où mène chaque fente de la mesure ; vide tant que ce n'est pas cherché.
    exits: Vec<Exit>,
    /// Ouvertures vers d'autres volumes : aire (m²) où passe le gaz, et débit d'eau (m³/s).
    links: BTreeMap<u64, [f64; 2]>,
    /// Eau (m³) sortie par les fentes sous son niveau, et par où : point et vitesse.
    dribble: (f64, Option<(DVec3, DVec3)>),
}

/// Volume ouvert, qui peut se refermer, ou pièce posée qui peut en fermer un en tombant.
struct Ajar {
    inside: Vec<DVec3>,
    piece: Option<PartId>,
    /// Température (K) de l'eau qu'il contenait.
    warm: f64,
    wait: u32,
    tries: u32,
    /// `Chambers::version` au dernier essai manqué : tant qu'elle n'a pas changé, chercher de
    /// nouveau ne trouverait rien.
    missed: Option<u64>,
}

#[derive(Default)]
pub struct Chambers {
    chambers: Vec<Chamber>,
    /// Prochain numéro de volume.
    next: u64,
    ajar: Vec<Ajar>,
    /// Place des pièces et bassin à la dernière recherche, et nombre de leurs changements.
    seen: (Vec<(PartId, Wall)>, Basin),
    version: u64,
    /// Recherches de volumes faites.
    #[cfg(test)]
    searches: u32,
    /// Pièces posées ou chauffées, autour desquelles chercher.
    unseen: Vec<PartId>,
    /// Surface de chaque pièce.
    surfaces: BTreeMap<PartId, Arc<physics_fluids::Panels>>,
    /// Ce qui attend qu'un volume se trouve autour de ces points : eau (m³), surpression (Pa)
    /// et température (K).
    stocks: Vec<(DVec3, [f64; 3])>,
    /// Eau (m³) des volumes qui se sont ouverts ou qui fuient, où la rendre, et sa vitesse.
    freed: Vec<(Vec<DVec3>, DVec3, f64)>,
    /// Volumes ouverts sous pression : centre, rayon (m) et énergie (J) du gaz.
    blasts: Vec<(DVec3, f64, f64)>,
}

/// Un volume dont le milieu est dans ce bloc appartient au bassin de la scène.
type Basin = Option<(DVec3, DVec3)>;

/// Point d'appui et force (N) sur une pièce.
type Push = (PartId, DVec3, DVec3);

impl Chambers {
    /// Ce que contiendra le volume qui se trouvera autour de `point` : eau (m³), surpression
    /// (Pa) et température (K).
    pub fn fill(&mut self, point: DVec3, stock: [f64; 3]) {
        self.stocks.push((point, stock));
    }

    /// Volumes fermés : leurs parois, un point du dedans, et de quoi les remplir de même.
    pub fn contents(&self) -> impl Iterator<Item = (BTreeSet<PartId>, DVec3, [f64; 3])> {
        self.chambers.iter().map(|chamber| {
            let walls = chamber.cavity.faces.iter().filter_map(|face| face.wall);
            let [pressure, temperature] = chamber.gauge();
            (
                walls.map(|rank| chamber.placed[rank].0).collect(),
                chamber.cavity.inside[0],
                [chamber.liquid(), pressure - AIR.pressure, temperature],
            )
        })
    }

    /// Température (K) et surpression (Pa) de ce que ferment les pièces `parts`, et sa fuite
    /// (m²). Entre plusieurs volumes, celui qui a le plus d'eau.
    pub fn heated(&self, parts: &[PartId]) -> Option<[f64; 3]> {
        let touches = |chamber: &&Chamber| {
            let mut walls = chamber.cavity.faces.iter().filter_map(|face| face.wall);
            walls.any(|rank| parts.contains(&chamber.placed[rank].0))
        };
        let most = |a: &&Chamber, b: &&Chamber| a.liquid().total_cmp(&b.liquid());
        let chamber = self.chambers.iter().filter(touches).max_by(most)?;
        let [pressure, temperature] = chamber.gauge();
        Some([temperature, pressure - AIR.pressure, chamber.leak])
    }

    /// Oublie ces pièces, autour desquelles chercher.
    pub fn skip(&mut self, parts: &[PartId]) {
        self.unseen.retain(|id| !parts.contains(id));
    }

    /// Demande de chercher un volume fermé contre cette pièce.
    pub fn watch(&mut self, id: PartId) {
        self.unseen.push(id);
    }

    /// Vrai si cette pièce est une paroi d'un volume fermé.
    pub fn encloses(&self, id: PartId) -> bool {
        (self.chambers.iter()).any(|chamber| chamber.placed.iter().any(|(wall, _)| *wall == id))
    }

    /// Oublie la surface d'une pièce qui a changé de forme.
    pub fn forget(&mut self, id: PartId) {
        self.surfaces.remove(&id);
    }

    /// Note où sont les pièces : une recherche ne dépend que d'elles et du bassin.
    fn observe(&mut self, sides: &[Side], basin: Basin) {
        let (walls, then) = &self.seen;
        let same = *then == basin
            && walls.len() == sides.len()
            && walls.iter().zip(sides).all(|((id, wall), side)| {
                let now = &side.wall;
                *id == side.id
                    && wall.position == now.position
                    && wall.orientation == now.orientation
                    && Arc::ptr_eq(&wall.panels, &now.panels)
            });
        if !same {
            let walls = sides.iter().map(|s| (s.id, s.wall.clone())).collect();
            self.seen = (walls, basin);
            self.version += 1;
        }
    }

    /// Cherche les volumes fermés qui touchent la pièce `id`.
    fn look_around(&mut self, id: PartId, sides: &[Side], basin: Basin) -> bool {
        let Some(piece) = sides.iter().find(|s| s.id == id) else {
            return false;
        };
        let wall = &piece.wall;
        SEARCHED.iter().any(|coarse| {
            // Deux distances : une forme fine a des voisins proches.
            let from: Vec<DVec3> = (wall.panels.spots())
                .flat_map(|(x, normal)| [0.8, 1.6].map(|far| x + far * coarse * normal))
                .map(|x| wall.position + wall.orientation * x)
                .collect();
            self.find(&from, sides, *coarse, basin, AIR.temperature)
        })
    }

    fn find(
        &mut self,
        from: &[DVec3],
        sides: &[Side],
        coarse: f64,
        basin: Basin,
        warm: f64,
    ) -> bool {
        #[cfg(test)]
        {
            self.searches += 1;
        }
        let walls: Vec<Wall> = sides.iter().map(|s| s.wall.clone()).collect();
        let mut any = false;
        for found in enclosure(&walls, coarse).search(from) {
            let within = |x: DVec3| {
                basin.is_some_and(|(low, high)| x.cmpgt(low).all() && x.cmplt(high).all())
            };
            if within(center(&found)) {
                continue;
            }
            let fine = (found.volume.cbrt() / ACROSS).clamp(SIDES[0], SIDES[1]);
            // Une fente plus large que la maille fine ouvrirait le volume.
            let cavity = [fine, coarse.min(2.0 * fine), coarse]
                .into_iter()
                .find_map(|side| match enclosure(&walls, side).trace(&found.inside) {
                    Trace::Closed(cavity) => Some(cavity),
                    Trace::Open | Trace::Lost => None,
                });
            let Some(cavity) = cavity else { continue };
            // Déjà suivi : le même endroit, vu d'une autre pièce, ou ce qu'une pièce posée
            // vient d'en couper, que `follow` partagera.
            let middle = center(&cavity);
            let known = (self.chambers.iter()).any(|chamber| {
                chamber.has(cavity.inside[0])
                    || middle.cmpge(chamber.span[0]).all()
                        && middle.cmple(chamber.span[1]).all()
                        && (chamber.cavity.volume / cavity.volume - 1.0).abs() < 0.3
            });
            any = true;
            if known {
                continue;
            }
            let state = GasState::at_pressure(
                IdealGas::air(),
                AIR.pressure,
                AIR.temperature,
                cavity.volume,
            );
            if let Ok(state) = state {
                self.next += 1;
                self.chambers.push(Chamber {
                    id: self.next,
                    content: Content::Dry(EnclosedGas::new(state)),
                    fresh: true,
                    warm,
                    span: span(&cavity),
                    placed: sides.iter().map(|s| (s.id, s.wall.clone())).collect(),
                    leak: 0.0,
                    exits: Vec::new(),
                    links: BTreeMap::new(),
                    dribble: (0.0, None),
                    volume: cavity.volume,
                    age: 0,
                    cavity,
                });
            }
        }
        any
    }

    /// Fait passer l'eau de la nappe dans les volumes qui la contiennent.
    fn soak(&mut self, mut flood: Option<&mut Flood>, all: bool) -> Result<(), ThermalError> {
        for chamber in self.chambers.iter_mut().filter(|c| c.fresh || all) {
            let within = |x: DVec3| chamber.fresh && chamber.cavity.crosses(x, [x.z; 2]);
            let stock = self.stocks.iter().position(|(point, _)| within(*point));
            let stock = stock.map(|rank| self.stocks.swap_remove(rank).1);
            let [mut water, over, warm] = stock.unwrap_or_default();
            if warm > 0.0 {
                chamber.warm = warm;
            }
            if over > 0.0 {
                chamber.content = Content::Dry(EnclosedGas::new(GasState::at_pressure(
                    IdealGas::air(),
                    AIR.pressure + over,
                    AIR.temperature,
                    chamber.volume,
                )?));
            }
            if let Some(flood) = &mut flood {
                let [low, high] = chamber.span.map(|x| (x.x, x.y));
                water += flood.drain(|x, heights| {
                    x.x > low.0
                        && x.x < high.0
                        && x.y > low.1
                        && x.y < high.1
                        && chamber.cavity.crosses(x, heights)
                });
            }
            let fresh = std::mem::take(&mut chamber.fresh);
            if water > DAMP {
                chamber.pour(water, fresh)?;
            }
        }
        Ok(())
    }

    /// Avance ce qui est enfermé d'un pas de la scène, avec les pièces où elles sont. Rend les
    /// poussées, à appliquer avant que les pièces n'avancent.
    fn step(
        &mut self,
        sides: &[Side],
        mut fire: Option<&mut Fires>,
        basin: Basin,
    ) -> Result<Vec<Push>, ThermalError> {
        for mut ajar in std::mem::take(&mut self.ajar) {
            ajar.wait += 1;
            if ajar.wait.is_multiple_of(PAUSE) {
                ajar.tries += 1;
                let closed = ajar.missed != Some(self.version)
                    && match ajar.piece {
                        Some(id) => self.look_around(id, sides, basin),
                        None => (SEARCHED.iter())
                            .any(|c| self.find(&ajar.inside, sides, *c, basin, ajar.warm)),
                    };
                ajar.missed = Some(self.version);
                if closed || ajar.tries > TRIES {
                    continue;
                }
            }
            self.ajar.push(ajar);
        }
        let mut pushes = Vec::new();
        for mut chamber in std::mem::take(&mut self.chambers) {
            let before = chamber.volume;
            let change = chamber.follow(sides);
            if let Change::Jump(inside) = &change {
                self.jump(&mut chamber, before, inside, sides)?;
            }
            if matches!(change, Change::Opened) {
                let mut flash = 0.0;
                if let Content::Wet(vessel) = &chamber.content {
                    let (energy, left) = vessel.flash(AIR.pressure)?;
                    flash = energy;
                    let mut low = chamber.cavity.cells.clone();
                    low.truncate(low.len().div_ceil(8));
                    let left = left / WATER + chamber.dribble.0;
                    self.freed.push((low, DVec3::ZERO, left));
                }
                let [pressure, temperature] = chamber.gauge();
                let room = chamber.volume - chamber.liquid();
                if pressure - AIR.pressure > BURSTS {
                    let energy =
                        (pressure - AIR.pressure) * room / (IdealGas::air().gamma() - 1.0) + flash;
                    let radius = (0.75 * room / std::f64::consts::PI).cbrt();
                    self.blasts
                        .push((center(&chamber.cavity), radius.max(POCKET), energy));
                }
                self.ajar.push(Ajar {
                    inside: chamber.cavity.inside,
                    piece: None,
                    warm: temperature.min(OPEN),
                    wait: 0,
                    tries: 0,
                    missed: None,
                });
                continue;
            }
            self.chambers.push(chamber);
        }
        self.absorb()?;
        self.explore();
        // Une pièce du dedans qui ferme l'entrée d'un autre volume : la surpression qui
        // l'appuie sur ce trou.
        let mut shut: BTreeMap<PartId, f64> = BTreeMap::new();
        for chamber in &self.chambers {
            let over = chamber.gauge()[0] - AIR.pressure;
            shut.extend(chamber.inner(sides).iter().map(|side| (side.id, over)));
        }
        for mut chamber in std::mem::take(&mut self.chambers) {
            chamber.advance(sides, &mut fire)?;
            chamber.push(sides, &shut, &mut pushes);
            chamber.rub(sides, &mut pushes);
            if chamber.dribble.0 > DRIBBLE
                && let (volume, Some((point, velocity))) = std::mem::take(&mut chamber.dribble)
            {
                self.freed.push((vec![point], velocity, volume));
            }
            self.chambers.push(chamber);
        }
        self.mix()?;
        Ok(pushes)
    }

    /// Un volume a changé d'un coup, de `before` (m³) à ce qu'il mesure : il a gagné la place
    /// d'un autre, que [`Self::absorb`] réunira, ou il s'est coupé en deux.
    fn jump(
        &mut self,
        chamber: &mut Chamber,
        before: f64,
        inside: &[DVec3],
        sides: &[Side],
    ) -> Result<(), ThermalError> {
        if chamber.volume > before {
            return Ok(());
        }
        let lost: Vec<DVec3> = (inside.iter().copied())
            .filter(|x| !chamber.cavity.crosses(*x, [x.z; 2]))
            .collect();
        let walls: Vec<Wall> = sides.iter().map(|s| s.wall.clone()).collect();
        let around = enclosure(&walls, chamber.cavity.side);
        let mut rest = chamber.vessel()?;
        for cavity in around.search(&lost) {
            let known = (self.chambers.iter()).any(|other| other.has(center(&cavity)));
            // L'eau reste où elle est la plus basse : chacun prend selon sa place sous elle.
            let [mine, theirs] = [&chamber.cavity, &cavity].map(|cavity| {
                let low = cavity.cells.first().map_or(0.0, |c| c.z);
                let level = chamber.cavity.level(rest.liquid_volume());
                let under = cavity
                    .cells
                    .iter()
                    .filter(|c| c.z <= level.max(low))
                    .count();
                under as f64 * cavity.side.powi(3)
            });
            let liquid = rest.liquid_volume() * theirs / (mine + theirs);
            let volume = rest.volume() * cavity.volume / (cavity.volume + chamber.cavity.volume);
            if known {
                continue;
            }
            let Ok([left, gone]) = rest.split(volume, liquid) else {
                continue;
            };
            rest = left;
            self.next += 1;
            self.chambers.push(Chamber {
                id: self.next,
                content: Content::Wet(Box::new(gone)),
                fresh: false,
                warm: gone.temperature(),
                span: span(&cavity),
                placed: sides.iter().map(|s| (s.id, s.wall.clone())).collect(),
                leak: 0.0,
                exits: Vec::new(),
                links: BTreeMap::new(),
                dribble: (0.0, None),
                volume: cavity.volume,
                age: 0,
                cavity,
            });
        }
        chamber.content = Content::Wet(Box::new(rest));
        Ok(())
    }

    /// Deux volumes qui occupent la même place n'en font plus qu'un.
    fn absorb(&mut self) -> Result<(), ThermalError> {
        let mut rank = 0;
        while rank < self.chambers.len() {
            let one = &self.chambers[rank];
            let same = (rank + 1..self.chambers.len()).find(|&other| {
                let two = &self.chambers[other];
                // Un seul des deux a pu être mesuré depuis que la cloison s'est ouverte.
                one.has(two.cavity.inside[0]) || two.has(one.cavity.inside[0])
            });
            let Some(other) = same else {
                rank += 1;
                continue;
            };
            let two = self.chambers.remove(other);
            let both = self.chambers[rank].vessel()?.join(&two.vessel()?)?;
            if two.cavity.volume > self.chambers[rank].cavity.volume {
                self.chambers[rank] = two;
            }
            self.chambers[rank].content = Content::Wet(Box::new(both));
        }
        Ok(())
    }

    /// Cherche où mènent les fentes des volumes mesurés à ce pas.
    fn explore(&mut self) {
        for rank in 0..self.chambers.len() {
            let chamber = &self.chambers[rank];
            if chamber.exits.len() == chamber.cavity.slits.len() {
                continue;
            }
            // Un chemin par côté : ses bouts voisins mènent au même endroit.
            let mut known: BTreeMap<_, Exit> = BTreeMap::new();
            let mut exits = Vec::new();
            for slit in &chamber.cavity.slits {
                if slit.area() == 0.0 {
                    exits.push(Exit::Blind);
                    continue;
                }
                let way = slit.out.to_array().map(|c| c.round() as i32);
                let exit = *known.entry((slit.walls, way)).or_insert_with(|| {
                    let ways = chamber.mouths(slit);
                    let into = ways.iter().find_map(|x| {
                        let there =
                            |other: &&Chamber| other.id != chamber.id && other.holds_near(*x);
                        Some(self.chambers.iter().find(there)?.id)
                    });
                    let free = ways.iter().find(|x| !chamber.holds_near(**x)).copied();
                    match into {
                        Some(id) => Exit::Chamber(id),
                        None if free.is_none() && chamber.is_inner(slit) => Exit::Blind,
                        None => Exit::World(free),
                    }
                });
                exits.push(exit);
            }
            self.chambers[rank].exits = exits;
        }
    }

    /// Le gaz et l'eau passent d'un volume à l'autre par leurs ouvertures.
    fn mix(&mut self) -> Result<(), ThermalError> {
        for rank in 0..self.chambers.len() {
            for (id, [area, flow]) in self.chambers[rank].links.clone() {
                let Some(other) = self.chambers.iter().position(|c| c.id == id) else {
                    continue;
                };
                // Vue des deux côtés, l'ouverture ne compte qu'une fois, par son col.
                let back = self.chambers[other].links.get(&self.chambers[rank].id);
                let back = back.map_or(0.0, |link| link[0]);
                let area = match (area, back) {
                    (_, back) if back > 0.0 && other < rank => 0.0,
                    (area, back) if back > 0.0 => area.min(back),
                    (area, _) => area,
                };
                if area <= 0.0 && flow <= 0.0 {
                    continue;
                }
                let mut one = self.chambers[rank].vessel()?;
                let mut two = self.chambers[other].vessel()?;
                if area > 0.0 {
                    one.exchange(&mut two, area, TIME_STEP)?;
                }
                if flow > 0.0 {
                    let warm = one.temperature();
                    let taken = one.tap(WATER * flow * TIME_STEP)?;
                    if taken > 0.0 && two.pour(taken, warm).is_err() {
                        // L'autre est plein : l'eau reste.
                        one.pour(taken, warm)?;
                    }
                }
                self.chambers[rank].content = Content::Wet(Box::new(one));
                self.chambers[other].content = Content::Wet(Box::new(two));
            }
        }
        Ok(())
    }

    /// Un volume est fermé, ou presque.
    pub fn any(&self) -> bool {
        !(self.chambers.is_empty() && self.ajar.is_empty())
    }

    /// Volume (m³), pression (Pa), température (K) et fuite (m²) de chaque volume fermé.
    #[cfg(test)]
    pub fn states(&self) -> impl Iterator<Item = [f64; 4]> {
        self.chambers.iter().map(|chamber| {
            let [pressure, temperature] = chamber.gauge();
            [chamber.volume, pressure, temperature, chamber.leak]
        })
    }

    pub fn lines(&self) -> Vec<String> {
        /// Volumes décrits au plus.
        const SHOWN: usize = 3;
        let mut lines = Vec::new();
        for chamber in self.chambers.iter().take(SHOWN) {
            let [pressure, temperature] = chamber.gauge();
            let kind = match chamber.content {
                Content::Dry(_) => "AIR ENFERME",
                Content::Wet(_) => "CHAUDIERE",
            };
            let tight = if chamber.dribble.1.is_some() {
                "L EAU FUIT".into()
            } else if chamber.leak > 0.0 {
                format!("FUITE: {:.1} CM2", 1e4 * chamber.leak)
            } else {
                "ETANCHE".into()
            };
            lines.push(format!(
                "{kind}: {:.1} L   {:.3} BAR   {:.0} C   {tight}",
                1e3 * chamber.volume,
                1e-5 * pressure,
                temperature - 273.15
            ));
            if let Content::Wet(vessel) = &chamber.content {
                let [_, vapor, liquid] = vessel.masses();
                let boils = if vessel.boils(AIR.pressure) {
                    "   ELLE BOUT"
                } else {
                    ""
                };
                lines.push(format!(
                    "  EAU: {liquid:.2} KG   VAPEUR: {:.0} G{boils}",
                    1e3 * vapor
                ));
            }
        }
        lines
    }

    /// L'eau enfermée, en tranches qui suivent ses parois.
    pub fn drawn(&self) -> Vec<Drawn> {
        let mut drawn = Vec::new();
        for chamber in &self.chambers {
            let level = chamber.level();
            let [low, high] = chamber.span;
            if level <= low.z {
                continue;
            }
            let side = chamber.cavity.side;
            let slice = |from: DVec3, to: DVec3| Drawn {
                position: 0.5 * (from + to),
                orientation: DQuat::IDENTITY,
                visual: Visual {
                    mesh: Mesh::Cube,
                    scale: 0.5 * (to - from),
                    color: [0.10, 0.38, 0.62],
                    opacity: 0.6,
                    material: None,
                },
            };
            let size = high - low;
            if chamber.cavity.volume > 0.95 * size.x * size.y * size.z {
                drawn.push(slice(low, high.with_z(level)));
                continue;
            }
            // Rangées de mailles de la couche la plus proche de la surface.
            let cells = &chamber.cavity.cells;
            let near = |z: f64| (z - level).abs();
            let z = (cells.iter().map(|c| c.z))
                .fold(f64::INFINITY, |a, z| if near(z) < near(a) { z } else { a });
            let mut rows: BTreeMap<i64, [f64; 2]> = BTreeMap::new();
            for c in cells.iter().filter(|c| c.z == z) {
                let row = rows.entry((c.y / side).round() as i64).or_insert([c.x; 2]);
                *row = [row[0].min(c.x), row[1].max(c.x)];
            }
            for (row, [from, to]) in rows {
                let y = row as f64 * side;
                drawn.push(slice(
                    DVec3::new(from - side, y - 0.5 * side, low.z),
                    DVec3::new(to + side, y + 0.5 * side, level),
                ));
            }
        }
        drawn
    }
}

impl Chamber {
    /// Son contenu, vapeur comprise.
    fn vessel(&self) -> Result<SteamVessel, ThermalError> {
        match &self.content {
            Content::Dry(gas) => SteamVessel::around(gas.state()),
            Content::Wet(vessel) => Ok(**vessel),
        }
    }

    /// Vrai si `x` est dans ce volume.
    fn has(&self, x: DVec3) -> bool {
        x.cmpge(self.span[0]).all()
            && x.cmple(self.span[1]).all()
            && self.cavity.crosses(x, [x.z; 2])
    }

    /// Vrai si `x` est dans ce volume, ou à moins d'une maille : contre une paroi, un point
    /// libre n'est au centre d'aucune maille.
    fn holds_near(&self, x: DVec3) -> bool {
        let side = self.cavity.side;
        let steps = [-side, 0.0, side];
        if x.cmplt(self.span[0] - side).any() || x.cmpgt(self.span[1] + side).any() {
            return false;
        }
        self.has(x)
            || (steps.iter())
                .any(|dx| (steps.iter()).any(|dy| self.has(x + DVec3::new(*dx, *dy, 0.0))))
    }

    /// Pression (Pa) et température (K).
    fn gauge(&self) -> [f64; 2] {
        match &self.content {
            Content::Dry(gas) => [gas.state().pressure(), gas.state().temperature()],
            Content::Wet(vessel) => [vessel.pressure(), vessel.temperature()],
        }
    }

    /// Volume de l'eau, en m³.
    fn liquid(&self) -> f64 {
        match &self.content {
            Content::Dry(_) => 0.0,
            Content::Wet(vessel) => vessel.liquid_volume(),
        }
    }

    /// Hauteur de la surface de l'eau, ou du fond, en m.
    fn level(&self) -> f64 {
        self.cavity.level(self.liquid())
    }

    /// Ajoute `water` (m³) à la température du dehors. Un volume `fresh` était ouvert : son air
    /// est déjà humide.
    fn pour(&mut self, water: f64, fresh: bool) -> Result<(), ThermalError> {
        /// Part laissée au gaz dans un volume plein.
        const LEFT: f64 = 1.02;
        let mass = WATER * water;
        let volume = self.volume.max(LEFT * (water + self.liquid()));
        let mut vessel = match &self.content {
            Content::Dry(_) if fresh => {
                let vessel = SteamVessel::new(mass, volume, self.gauge()[0], self.warm)?;
                self.content = Content::Wet(Box::new(vessel));
                return Ok(());
            }
            Content::Dry(gas) => SteamVessel::around(gas.state())?,
            Content::Wet(vessel) => **vessel,
        };
        vessel.advance(volume, TIME_STEP, &[], 0.0, AIR)?;
        vessel.pour(mass, AIR.temperature)?;
        self.content = Content::Wet(Box::new(vessel));
        Ok(())
    }

    /// Volume donné au contenu : jamais si petit que le gaz soit trop raide pour le pas.
    fn room(&self, sides: &[Side]) -> f64 {
        let mut areas: BTreeMap<BodyId, (f64, DVec3)> = BTreeMap::new();
        for face in &self.cavity.faces {
            let Some(rank) = face.wall else { continue };
            let id = self.placed[rank].0;
            if let Some(body) = sides.iter().find(|s| s.id == id).and_then(|s| s.body) {
                (areas.entry(body.id).or_insert((body.mass, DVec3::ZERO))).1 += face.area;
            }
        }
        let soft: f64 = (areas.values())
            .map(|(mass, area)| area.length_squared() / mass)
            .sum();
        let [pressure, _] = self.gauge();
        let least = IdealGas::air().gamma() * pressure * soft * TIME_STEP * TIME_STEP / STIFF;
        self.volume.max(self.liquid() * 1.001 + least.max(1e-6))
    }

    /// Avance le contenu d'un pas, qui prend sa chaleur aux pièces.
    fn advance(
        &mut self,
        sides: &[Side],
        fire: &mut Option<&mut Fires>,
    ) -> Result<(), ThermalError> {
        let level = self.level();
        let wet = self.liquid() > 0.0;
        // Aires à sec et mouillée de chaque pièce.
        let mut areas: BTreeMap<Option<PartId>, [f64; 2]> = BTreeMap::new();
        for face in &self.cavity.faces {
            let under = if wet {
                ((level - face.point.z) / self.cavity.side + 0.5).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let id = face.wall.map(|rank| self.placed[rank].0);
            let [dry, soaked] = areas.entry(id).or_default();
            *dry += (1.0 - under) * face.area.length();
            *soaked += under * face.area.length();
        }
        let (condensing, [_, inside]) = match &self.content {
            Content::Dry(_) => (0.0, self.gauge()),
            Content::Wet(vessel) => (vessel.condensation(), self.gauge()),
        };
        let walls: Vec<HeatedWall> = (areas.iter())
            .map(|(id, [dry, soaked])| {
                let known = |f: fn(&Fires, PartId) -> Option<f64>| f(fire.as_deref()?, (*id)?);
                // Le sol et les pièces que le feu ne suit pas n'échangent que comme à l'air.
                let grip = known(Fires::grip).unwrap_or(EXCHANGE);
                let temperature = known(Fires::surface).unwrap_or(AIR.temperature);
                // La vapeur se condense sur une paroi plus froide qu'elle.
                let gas = if temperature < inside {
                    (EXCHANGE + condensing).min(grip.max(EXCHANGE))
                } else {
                    EXCHANGE
                };
                HeatedWall {
                    exchange: gas * dry + grip * soaked,
                    temperature,
                }
            })
            .collect();
        self.dribble.1 = None;
        self.seep(level)?;
        let room = self.room(sides);
        let heats = match &mut self.content {
            Content::Dry(gas) => gas.advance(room, TIME_STEP, &walls, self.leak, AIR)?,
            Content::Wet(vessel) => vessel.advance(room, TIME_STEP, &walls, self.leak, AIR)?,
        };
        if let Some(fire) = fire {
            for (id, heat) in areas.keys().zip(heats) {
                if let Some(id) = id {
                    fire.draw(*id, heat);
                }
            }
        }
        Ok(())
    }

    /// Partage les fentes : le gaz passe par `leak`, et l'eau sort par celles qui sont sous
    /// `level`, à la vitesse de Torricelli.
    fn seep(&mut self, level: f64) -> Result<(), ThermalError> {
        /// Part du débit idéal qui passe un bord vif.
        const NARROWS: f64 = 0.61;
        let over = self.gauge()[0] - AIR.pressure;
        self.leak = 0.0;
        self.links.clear();
        let (mut flow, mut exit) = (0.0, None);
        for (slit, way) in self.cavity.slits.iter().zip(&self.exits) {
            let area = slit.area();
            if area == 0.0 || *way == Exit::Blind {
                continue;
            }
            let head = over + WATER * GRAVITY.length() * (level - slit.point.z);
            if level <= slit.point.z || head <= 0.0 || self.liquid() <= DAMP {
                match way {
                    Exit::Chamber(id) => self.links.entry(*id).or_default()[0] += area,
                    _ => self.leak += area,
                }
                continue;
            }
            let speed = (2.0 * head / WATER).sqrt();
            let point = match way {
                Exit::Chamber(id) => {
                    self.links.entry(*id).or_default()[1] += NARROWS * area * speed;
                    continue;
                }
                Exit::World(point) => *point,
                Exit::Blind => None,
            };
            flow += NARROWS * area * speed;
            exit = exit.or_else(|| Some((point?, speed * slit.out)));
        }
        if let (Content::Wet(vessel), Some(exit)) = (&mut self.content, exit) {
            let gone = vessel.tap(WATER * flow * TIME_STEP)? / WATER;
            self.dribble = (self.dribble.0 + gone, Some(exit));
        }
        Ok(())
    }

    /// Points libres où débouche une fente : droit devant, ou de côté, au bord de l'une des
    /// deux pièces.
    fn mouths(&self, slit: &Slit) -> Vec<DVec3> {
        const STEP: f64 = 0.02;
        const DEPTH: u32 = 25;
        const ASIDE: u32 = 6;
        const CLEAR: f64 = 0.02;
        let reach = STEP * f64::from(DEPTH + ASIDE);
        let near: Vec<&Wall> = (self.placed.iter())
            .map(|(_, wall)| wall)
            .filter(|w| {
                slit.point.cmpge(w.low - reach).all() && slit.point.cmple(w.high + reach).all()
            })
            .collect();
        let gap = |x: DVec3| {
            // Plus loin que `CLEAR`, la distance exacte ne sert pas.
            (near.iter())
                .filter(|w| x.clamp(w.low, w.high).distance_squared(x) <= CLEAR * CLEAR)
                .map(|wall| {
                    let local = wall.orientation.inverse() * (x - wall.position);
                    wall.panels.distance(local).0
                })
                .fold(x.z.min(2.0 * CLEAR), f64::min)
        };
        let middle = slit.point + 0.5 * slit.gap * slit.normal;
        let mut found = Vec::new();
        for k in 1..=DEPTH {
            let along = middle + STEP * f64::from(k) * slit.out;
            let here = gap(along);
            if here > CLEAR {
                found.push(along);
                break;
            }
            if here <= 0.0 {
                break;
            }
            for way in [-slit.normal, slit.normal] {
                let aside = (1..=ASIDE)
                    .map(|k| along + 0.5 * STEP * f64::from(k) * way)
                    .map(|x| (x, gap(x)))
                    .take_while(|(_, gap)| *gap > 0.0)
                    .find(|(_, gap)| *gap > CLEAR);
                found.extend(aside.map(|(x, _)| x));
            }
        }
        found
    }

    /// Vrai si l'un des deux corps est entier dans le volume.
    fn is_inner(&self, slit: &Slit) -> bool {
        (slit.walls.iter().flatten()).any(|&rank| self.holds(&self.placed[rank].1))
    }

    /// Vrai si la boîte de `wall` est dans celle du volume.
    fn holds(&self, wall: &Wall) -> bool {
        const EDGE: f64 = 2e-3;
        let [low, high] = [self.span[0] - EDGE, self.span[1] + EDGE];
        wall.low.cmpge(low).all() && wall.high.cmple(high).all()
    }

    /// Pièces libres entières dans le volume, avec tout le corps qui les porte.
    fn inner<'a>(&self, sides: &'a [Side]) -> Vec<&'a Side> {
        (sides.iter())
            .filter(|s| self.placed.iter().any(|(id, _)| *id == s.id))
            .filter(|s| {
                s.body.is_some_and(|body| {
                    (sides.iter())
                        .filter(|t| t.body.is_some_and(|b| b.id == body.id))
                        .all(|t| self.holds(&t.wall))
                })
            })
            .collect()
    }

    /// Poussée d'Archimède et traînée d'une pièce libre plongée dans l'eau de surface `level` :
    /// la pression de l'eau sur toute sa surface, dessous compris.
    fn float(&self, side: &Side, level: f64, pushes: &mut Vec<Push>) {
        /// Traînée rapportée aux faces tournées vers le courant.
        const DRAG: f64 = 1.0;
        let (Some(body), wall) = (side.body, &side.wall) else {
            return;
        };
        let mut loads = (wall.panels).loads(wall.position, wall.orientation, |x, normal| {
            let deep = (level - x.z).max(0.0);
            if deep == 0.0 {
                return 0.0;
            }
            let against = side.velocity(x).dot(normal);
            WATER * (GRAVITY.length() * deep + 0.5 * DRAG * against * against.abs())
        });
        // Un pas de freinage ne renverse pas la vitesse d'une pièce très légère.
        let total: DVec3 = loads.iter().map(|(_, force)| *force).sum();
        let weight = body.mass * GRAVITY.length();
        let most = weight + 0.5 * body.mass * (body.velocity.length() + 1.0) / TIME_STEP;
        if total.length() > most {
            let share = most / total.length();
            loads.iter_mut().for_each(|(_, force)| *force *= share);
        }
        pushes.extend(loads.into_iter().map(|(x, force)| (side.id, x, force)));
    }

    /// Frottement des joints : chaque corps qui glisse contre un autre est freiné, au plus de
    /// ce qui l'arrêterait en un pas.
    fn rub(&self, sides: &[Side], pushes: &mut Vec<Push>) {
        let over = (self.gauge()[0] - AIR.pressure).max(0.0);
        let hold = RUBS * SEAL * (SQUEEZE + over);
        let find = |rank: Option<usize>| {
            let id = self.placed[rank?].0;
            sides.iter().find(|s| s.id == id)
        };
        let body = |side: Option<&Side>| side.and_then(|s| s.body);
        // Par couple de corps : force au plus, et bouts de joint qui glissent.
        type Pair<'a> = (f64, f64, Vec<(DVec3, DVec3, f64, [Option<&'a Side>; 2])>);
        let mut pairs: BTreeMap<[Option<BodyId>; 2], Pair> = BTreeMap::new();
        for slit in &self.cavity.slits {
            if slit.gap >= SEAL || self.is_inner(slit) {
                continue;
            }
            let ends = slit.walls.map(find);
            let bodies = ends.map(body);
            let ids = bodies.map(|b| b.map(|b| b.id));
            if ids[0] == ids[1] {
                continue;
            }
            let [one, two] = ends.map(|s| s.map_or(DVec3::ZERO, |s| s.velocity(slit.point)));
            let slide = (two - one).reject_from_normalized(slit.normal);
            if slide.length() < CREEP {
                continue;
            }
            let lightest = (bodies.iter().flatten()).fold(f64::INFINITY, |m, b| m.min(b.mass));
            let pair = pairs.entry(ids).or_insert((0.0, lightest, Vec::new()));
            let force = hold * slit.length;
            pair.0 += force;
            pair.2.push((slit.point, slide, force, ends));
        }
        for (all, mass, spots) in pairs.into_values() {
            let least = all * TIME_STEP / mass;
            for (point, slide, force, [one, two]) in spots {
                let force = force * slide / slide.length().max(least);
                pushes.extend(one.map(|s| (s.id, point, force)));
                pushes.extend(two.map(|s| (s.id, point, -force)));
            }
        }
    }

    /// Poussées du gaz et de l'eau : une force par morceau de paroi, à son centre de poussée.
    fn push(&self, sides: &[Side], shut: &BTreeMap<PartId, f64>, pushes: &mut Vec<Push>) {
        let over = self.gauge()[0] - AIR.pressure;
        let wet = self.liquid() > 0.0;
        let pressed = |rank: usize| shut.get(&self.placed[rank].0).copied();
        let mut walls = self.cavity.faces.iter().filter_map(|face| face.wall);
        if over.abs() <= FAINT && !wet && !walls.any(|rank| pressed(rank).is_some()) {
            return;
        }
        let level = self.level();
        // Une pièce du dedans : le gaz la serre de partout, l'eau la porte.
        let inner = self.inner(sides);
        for side in &inner {
            self.float(side, level, pushes);
        }
        let mut patches: BTreeMap<_, (f64, DVec3, DVec3)> = BTreeMap::new();
        for face in &self.cavity.faces {
            let Some(rank) = face.wall else { continue };
            if inner.iter().any(|s| s.id == self.placed[rank].0) {
                continue;
            }
            let deep = if wet {
                (level - face.point.z).max(0.0)
            } else {
                0.0
            };
            // Un clapet : ce qui l'appuie de l'autre côté du trou.
            let behind = pressed(rank).unwrap_or(0.0);
            let load = over - behind + WATER * GRAVITY.length() * deep;
            let main = face.area.abs().max_position();
            let key = (
                self.placed[rank].0,
                main,
                face.area[main] > 0.0,
                (face.point / PATCH).floor().to_array().map(|c| c as i32),
            );
            let patch = patches.entry(key).or_default();
            let size = face.area.length() * load.abs().max(1e-9);
            patch.0 += size;
            patch.1 += size * face.point;
            patch.2 += load * face.area;
        }
        pushes.extend(
            (patches.into_iter()).map(|((id, ..), (size, point, force))| (id, point / size, force)),
        );
    }

    /// Suit le volume. Tant que ses pièces ont peu bougé, il change de ce que ses faces
    /// balaient : exact pour une face plane qui glisse. Sinon, il est mesuré à nouveau.
    fn follow(&mut self, sides: &[Side]) -> Change {
        /// Déplacement d'une paroi depuis la mesure, en mailles.
        const DRIFT: f64 = 0.5;
        /// Déplacement (m) négligé, et pas au plus sans mesurer la fente d'une paroi qui bouge.
        const STILL: f64 = 1e-5;
        const LATEST: u32 = 5;
        /// Part du volume qui ne change jamais en une mesure par le seul glissement des parois.
        const JUMP: f64 = 0.15;
        self.age += 1;
        let late = self.age >= LATEST;
        let still = if late {
            STILL
        } else {
            DRIFT * self.cavity.side
        };
        // Une pièce qui ne borde pas le volume n'y entre qu'en déplaçant une paroi ou par une
        // ouverture, qui l'aurait ouvert : le volant d'une machine n'en change rien.
        let mut borders = vec![false; self.placed.len()];
        let faces = self.cavity.faces.iter().map(|face| face.wall);
        let slits = self.cavity.slits.iter().flat_map(|slit| slit.walls);
        for rank in faces.chain(slits).flatten() {
            borders[rank] = true;
        }
        let now: Option<Vec<&Wall>> = (self.placed.iter().zip(&borders))
            .map(|((id, wall), &border)| {
                let now = &sides.iter().find(|s| s.id == *id)?.wall;
                let turned = 2.0 * now.orientation.dot(wall.orientation).abs().min(1.0).acos();
                let moved = now.position.distance(wall.position) + turned * wall.panels.reach();
                let still = match (border, late) {
                    (true, _) => still,
                    (false, true) => DRIFT * self.cavity.side,
                    (false, false) => f64::INFINITY,
                };
                (moved < still && Arc::ptr_eq(&now.panels, &wall.panels)).then_some(now)
            })
            .collect();
        // Une pièce posée dedans depuis la mesure peut le couper en deux.
        let grown = (sides.iter()).any(|s| {
            s.wall.low.cmplt(self.span[1]).all()
                && s.wall.high.cmpgt(self.span[0]).all()
                && !self.placed.iter().any(|(id, _)| *id == s.id)
        });
        if let Some(now) = now.filter(|_| !grown) {
            let swept: f64 = (self.cavity.faces.iter())
                .filter_map(|face| {
                    let rank = face.wall?;
                    let (then, now) = (&self.placed[rank].1, now[rank]);
                    let local = then.orientation.inverse() * (face.point - then.position);
                    let moved = now.position + now.orientation * local - face.point;
                    Some(face.area.dot(moved))
                })
                .sum();
            self.volume = self.cavity.volume + swept;
            return if self.volume > 0.0 {
                Change::Smooth
            } else {
                Change::Opened
            };
        }
        let margin = 4.0 * self.cavity.side;
        let [low, high] = [self.span[0] - margin, self.span[1] + margin];
        let trace = |near: &[&Side]| {
            let walls: Vec<Wall> = near.iter().map(|s| s.wall.clone()).collect();
            enclosure(&walls, self.cavity.side).trace(&self.cavity.inside)
        };
        let mut near: Vec<&Side> = (sides.iter())
            .filter(|s| s.wall.low.cmplt(high).all() && s.wall.high.cmpgt(low).all())
            .collect();
        let mut found = trace(&near);
        if found == Trace::Open && near.len() < sides.len() {
            // Il donne peut-être dans un autre volume, dont les parois sont plus loin.
            near = sides.iter().collect();
            found = trace(&near);
        }
        match found {
            Trace::Closed(cavity) => {
                self.placed = (near.iter()).map(|s| (s.id, s.wall.clone())).collect();
                self.span = span(&cavity);
                let before = std::mem::replace(&mut self.volume, cavity.volume);
                self.age = 0;
                self.exits.clear();
                let old = std::mem::replace(&mut self.cavity, cavity);
                let jumped = (self.volume - before).abs();
                if jumped > JUMP * before.min(self.volume)
                    && jumped > 8.0 * self.cavity.side.powi(3)
                {
                    Change::Jump(old.inside)
                } else {
                    Change::Smooth
                }
            }
            Trace::Open | Trace::Lost => Change::Opened,
        }
    }
}

/// Les corps de la scène, posés au sol, avec des mailles de `side` (m).
fn enclosure(walls: &[Wall], side: f64) -> Enclosure<'_> {
    Enclosure::new(walls, Some(0.0), side).with_compute(super::compute())
}

fn span(cavity: &Cavity) -> [DVec3; 2] {
    (cavity.faces.iter()).fold([DVec3::INFINITY, DVec3::NEG_INFINITY], |[low, high], f| {
        [low.min(f.point), high.max(f.point)]
    })
}

fn center(cavity: &Cavity) -> DVec3 {
    cavity.inside.iter().sum::<DVec3>() / cavity.inside.len().max(1) as f64
}

impl Scene {
    /// Avance ce qui est enfermé, qui pousse les pièces.
    pub(super) fn confine(&mut self) {
        let next = self.chambers.unseen.pop();
        if next.is_none() && !self.chambers.any() {
            return;
        }
        let objects = &self.objects;
        let surfaces = &mut self.chambers.surfaces;
        surfaces.retain(|id, _| objects.contains_key(id));
        let mut sides = Vec::new();
        for (&id, object) in objects {
            let Some((position, orientation)) = self.structures.pose(&self.simulation, id) else {
                continue;
            };
            let panels = (surfaces.entry(id))
                .or_insert_with(|| Arc::new(burst::panels(&*object.shape)))
                .clone();
            let (low, high) = if object.shape.parts().is_empty() {
                bounds(&*object.shape, position, orientation)
            } else {
                let reach = DVec3::splat(panels.reach());
                (position - reach, position + reach)
            };
            let wall = Wall {
                panels,
                position,
                orientation,
                low,
                high,
            };
            let body = (self.structures.body(id))
                .filter(|_| !self.structures.anchored(id))
                .and_then(|id| {
                    let body = self.simulation.body(id)?;
                    Some(Carrier {
                        id,
                        mass: body.mass().0,
                        position: body.position().0,
                        velocity: body.velocity().0,
                        spin: (self.simulation.rotation(id))
                            .map_or(DVec3::ZERO, |r| r.angular_velocity),
                    })
                });
            sides.push(Side { id, wall, body });
        }
        let basin = self.basin();
        if next.is_some() || !self.chambers.ajar.is_empty() {
            self.chambers.observe(&sides, basin);
        }
        if let Some(id) = next
            && !self.chambers.look_around(id, &sides, basin)
            && sides.iter().any(|s| s.id == id && s.body.is_some())
        {
            // Posée en l'air, elle peut fermer un volume en tombant.
            self.chambers.ajar.push(Ajar {
                inside: Vec::new(),
                piece: Some(id),
                warm: AIR.temperature,
                wait: 0,
                tries: TRIES / 2,
                missed: Some(self.chambers.version),
            });
        }
        let often = self.simulation.step().is_multiple_of(u64::from(PAUSE));
        let result = (self.chambers.soak(self.flood.as_mut(), often)).and_then(|()| {
            self.follow_wet_walls();
            self.chambers.step(&sides, self.fire.as_mut(), basin)
        });
        match result {
            Ok(pushes) => {
                for (id, point, force) in pushes {
                    self.structures.press(id, point, force);
                }
            }
            Err(error) => self.broken = Some(format!("VOLUME ENFERME: {error}")),
        }
        for (center, radius, energy) in std::mem::take(&mut self.chambers.blasts) {
            if let Err(error) = self.release(center, (radius, energy), FINE) {
                self.broken = Some(format!("EXPLOSION: {error}"));
            }
        }
        for (from, velocity, volume) in std::mem::take(&mut self.chambers.freed) {
            if volume > DAMP {
                self.wetten(from[0]);
                if let Some(flood) = &mut self.flood {
                    flood.release(&from, velocity, volume);
                }
            }
        }
    }

    /// Le feu suit la température des pièces que l'eau enfermée touche.
    fn follow_wet_walls(&mut self) {
        let wet: Vec<PartId> = (self.chambers.chambers.iter())
            .filter(|c| matches!(c.content, Content::Wet(_)))
            .flat_map(|c| (c.cavity.faces.iter()).filter_map(|f| Some(c.placed[f.wall?].0)))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .filter(|id| (self.fire.as_ref()).is_none_or(|fire| fire.grip(*id).is_none()))
            .collect();
        for id in wet {
            let (Some(near), Some(object)) = (self.near(id), self.objects.get(&id)) else {
                continue;
            };
            (self
                .fire
                .get_or_insert_with(|| Fires::new(None).with_haste(self.haste)))
            .follow(&near, || burst::panels(&*object.shape).area());
        }
    }
}

#[cfg(test)]
mod tests {
    use physics_structures::Fixing;

    use super::*;
    use crate::build::Brush;
    use crate::scene::{Kind, material};

    const STEPS: u32 = 120;
    /// Loin du mur de la scène.
    const AWAY: DVec3 = DVec3::new(0.0, -8.0, 0.0);

    /// Pose une pièce comme le ferait un joueur.
    fn put(
        scene: &mut Scene,
        (name, fixing): (&str, Fixing),
        center: [f64; 3],
        size: [f64; 3],
    ) -> PartId {
        let brush = Brush {
            size: DVec3::from_array(size),
            material: material(name),
            ..Brush::default()
        };
        let mut pending = scene.pending(
            brush,
            brush.model().unwrap(),
            AWAY + DVec3::from_array(center),
        );
        pending.set_all(fixing);
        scene.confirm(pending).unwrap();
        *scene.objects.keys().last().unwrap()
    }

    /// Boîte posée au sol, de 40 cm de côté et 30 cm de haut à l'intérieur : son fond, et son
    /// couvercle.
    fn chest(scene: &mut Scene, walls: (&str, Fixing), lid: (&str, Fixing)) -> [PartId; 2] {
        let floor = put(
            scene,
            ("ACIER", Fixing::Anchor),
            [0.0, 0.0, 0.025],
            [0.5, 0.5, 0.05],
        );
        for side in [-0.225, 0.225] {
            put(scene, walls, [side, 0.0, 0.2], [0.05, 0.5, 0.3]);
            put(scene, walls, [0.0, side, 0.2], [0.4, 0.05, 0.3]);
        }
        let lid = put(scene, lid, [0.0, 0.0, 0.375], [0.5, 0.5, 0.05]);
        [floor, lid]
    }

    /// Force (N) sur le piston des scènes qui monte : son poids, et le frottement de son joint
    /// de 1,6 m de tour.
    fn carried(weight: f64) -> f64 {
        weight + RUBS * SEAL * (SQUEEZE + weight / 0.16) * 1.6
    }

    fn only(scene: &Scene) -> [f64; 4] {
        let states: Vec<_> = scene.chambers.states().collect();
        assert_eq!(states.len(), 1, "{states:?}");
        states[0]
    }

    #[test]
    fn a_resting_piece_is_searched_again_only_after_something_moves() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let steel = ("ACIER", Fixing::Anchor);
        // Une boîte ouverte, puis son couvercle lâché bien au-dessus.
        let floor = put(&mut scene, steel, [0.0, 0.0, 0.025], [0.5, 0.5, 0.05]);
        for side in [-0.225, 0.225] {
            put(&mut scene, steel, [side, 0.0, 0.2], [0.05, 0.5, 0.3]);
            put(&mut scene, steel, [0.0, side, 0.2], [0.4, 0.05, 0.3]);
        }
        run(&mut scene, 8 * PAUSE);
        let searches = scene.chambers.searches;
        run(&mut scene, 8 * PAUSE);
        assert_eq!(scene.chambers.searches, searches, "{floor:?}");
        assert!(!scene.chambers.encloses(floor));

        let loose = ("ACIER", Fixing::Resting);
        put(&mut scene, loose, [0.0, 0.0, 1.0], [0.5, 0.5, 0.05]);
        run(&mut scene, 8 * PAUSE);
        assert!(scene.chambers.encloses(floor));
    }

    fn run(scene: &mut Scene, steps: u32) {
        for _ in 0..steps {
            scene.step().unwrap();
        }
    }

    #[test]
    fn heated_air_lifts_a_piston_at_constant_pressure() {
        let mut scene = Scene::new(Kind::Piston).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        let (floor, piston) = (ids[0], ids[5]);
        for _ in 0..12 {
            scene.step().unwrap();
        }
        let [volume, pressure, temperature, _] = only(&scene);
        let amount = pressure * volume / temperature;
        // Poids de 69 kg sur 40 cm de côté.
        let weight = 2170.0 * 0.399 * 0.399 * 0.2 * 9.81;
        let mut means = Vec::new();
        for second in 0..20 {
            if second >= 3 && second % 2 == 0 {
                scene.heat(floor, None);
            }
            let (mut height, mut over) = (0.0, 0.0);
            for _ in 0..STEPS {
                scene.step().unwrap();
                let [volume, pressure, temperature, leak] = only(&scene);
                assert_eq!(leak, 0.0);
                assert!((pressure * volume / temperature / amount - 1.0).abs() < 1e-9);
                height += scene.placed(piston).unwrap().0.z / f64::from(STEPS);
                over += (pressure - AIR.pressure) / f64::from(STEPS);
            }
            println!(
                "{second} s : {height:.4} m, {over:.0} Pa, {:.0} K",
                only(&scene)[2]
            );
            means.push([height, over]);
        }
        let [height, over] = means[19];
        assert!((over * 0.16 / carried(weight) - 1.0).abs() < 0.03, "{over}");
        assert!(height > means[5][0] + 0.03, "{height}");
    }

    #[test]
    fn a_sealed_chest_gains_pressure_with_heat() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        let [floor, _] = chest(&mut scene, steel, steel);
        for k in 0..10 * STEPS {
            if k % 60 == 0 {
                scene.heat(floor, None);
            }
            scene.step().unwrap();
        }
        let [volume, pressure, temperature, leak] = only(&scene);
        println!(
            "{volume} {pressure} {temperature} {leak} {:?}",
            scene.take_broken()
        );
        assert!((volume / 0.048 - 1.0).abs() < 0.01 && leak == 0.0);
        assert!(temperature > 330.0);
        let law = AIR.pressure * temperature / AIR.temperature;
        assert!((pressure / law - 1.0).abs() < 1e-3);
    }

    #[test]
    fn a_resting_lid_lets_air_out_when_pressure_carries_it() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        let [floor, lid] = chest(&mut scene, steel, ("ACIER", Fixing::Resting));
        scene.step().unwrap();
        let start = only(&scene);
        let mut most: f64 = 0.0;
        for k in 0..15 * STEPS {
            if k % 60 == 0 {
                scene.heat(floor, None);
            }
            scene.step().unwrap();
            most = most.max(only(&scene)[1]);
        }
        let end = only(&scene);
        // 98 kg sur 40 cm de côté.
        let carried = 7850.0 * 0.5 * 0.5 * 0.05 * 9.81 / 0.16;
        assert!(((most - AIR.pressure) / carried - 1.0).abs() < 0.1);
        // De l'air est sorti, et le couvercle est resté à sa place.
        let amount = |[volume, pressure, temperature, _]: [f64; 4]| pressure * volume / temperature;
        assert!(amount(end) < 0.95 * amount(start));
        assert!((scene.placed(lid).unwrap().0.z - 0.375).abs() < 0.02);
    }

    #[test]
    fn pressure_breaks_a_thin_glass_lid_and_escapes() {
        // Une plaque deux fois plus mince cède sous quatre fois moins de pression.
        let burst = |thick: f64| {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let steel = ("ACIER", Fixing::Weld);
            let base = ("ACIER", Fixing::Anchor);
            let floor = put(&mut scene, base, [0.0, 0.0, 0.025], [0.9, 0.9, 0.05]);
            for side in [-0.425, 0.425] {
                put(&mut scene, steel, [side, 0.0, 0.2], [0.05, 0.9, 0.3]);
                put(&mut scene, steel, [0.0, side, 0.2], [0.8, 0.05, 0.3]);
            }
            let top = [0.0, 0.0, 0.35 + 0.5 * thick];
            put(&mut scene, ("VERRE", Fixing::Glue), top, [0.9, 0.9, thick]);
            for k in 0..30 * STEPS {
                if k % 30 == 0 {
                    scene.heat(floor, None);
                }
                scene.step().unwrap();
                if scene.take_broken().is_some() {
                    let over = only(&scene)[1] - AIR.pressure;
                    for _ in 0..STEPS {
                        scene.step().unwrap();
                    }
                    let left = scene.chambers.states().map(|s| s[1] - AIR.pressure);
                    return (over, left.fold(0.0, f64::max));
                }
            }
            panic!("le verre de {thick} m a tenu");
        };
        let (thick, thin) = (burst(0.02), burst(0.01));
        println!("{thick:?} {thin:?}");
        assert!((3.0..5.0).contains(&(thick.0 / thin.0)));
        assert!(thick.1 < 0.1 * thick.0 && thin.1 < 0.1 * thin.0);
    }

    /// Remplit la boîte au jet, jusqu'à `volume` (m³) dedans.
    fn fill(scene: &mut Scene, volume: f64) {
        let above = AWAY + DVec3::new(0.0, 0.0, 1.0);
        scene.hose(Some((above, -DVec3::Z)));
        for _ in 0..(volume / 0.015 * 120.0) as u32 {
            scene.step().unwrap();
        }
        scene.hose(None);
        for _ in 0..2 * STEPS {
            scene.step().unwrap();
        }
    }

    fn water(scene: &Scene) -> [f64; 3] {
        match &scene.chambers.chambers[0].content {
            Content::Wet(vessel) => vessel.masses(),
            Content::Dry(_) => [0.0; 3],
        }
    }

    /// Marmite de 48 L, avec 4 L d'eau, et son couvercle.
    fn pot(lid: (&str, Fixing), thick: f64) -> (Scene, [PartId; 2]) {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        let base = ("ACIER", Fixing::Anchor);
        let floor = put(&mut scene, base, [0.0, 0.0, 0.025], [0.5, 0.5, 0.05]);
        for side in [-0.225, 0.225] {
            put(&mut scene, steel, [side, 0.0, 0.2], [0.05, 0.5, 0.3]);
            put(&mut scene, steel, [0.0, side, 0.2], [0.4, 0.05, 0.3]);
        }
        fill(&mut scene, 0.004);
        let at = [0.0, 0.0, 0.35 + 0.5 * thick];
        let lid = put(&mut scene, lid, at, [0.5, 0.5, thick]);
        scene.step().unwrap();
        (scene, [floor, lid])
    }

    #[test]
    fn steam_lifts_the_piston_at_constant_pressure() {
        let mut scene = Scene::new(Kind::Steam).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        let weight = 2170.0 * 0.399 * 0.399 * 0.2 * 9.81;
        let mut over = 0.0;
        for k in 0..40 * STEPS {
            if k == 0 || k == 960 {
                scene.heat(ids[0], None);
            }
            scene.step().unwrap();
            if k >= 30 * STEPS {
                over += (only(&scene)[1] - AIR.pressure) / f64::from(10 * STEPS);
            }
        }
        let height = scene.placed(ids[5]).unwrap().0.z;
        let [air, vapor, liquid] = water(&scene);
        println!("{height} m, {over} Pa, {vapor} kg, {liquid} kg, {air} kg");
        assert!((over * 0.16 / carried(weight) - 1.0).abs() < 0.03);
        assert!(height > 0.65);
        assert!((vapor + liquid - 1.996).abs() < 1e-9);
    }

    #[test]
    fn poured_water_boils_at_a_hundred_degrees_under_a_loose_lid() {
        let (mut scene, [floor, lid]) = pot(("PIN", Fixing::Resting), 0.05);
        let before: f64 = water(&scene)[1..].iter().sum();
        assert!((before / 3.99 - 1.0).abs() < 0.01, "{before}");
        let mut hottest: f64 = 0.0;
        for k in 0..45 * STEPS {
            if k % 240 == 0 {
                scene.heat(floor, None);
            }
            scene.step().unwrap();
            for state in scene.chambers.states() {
                hottest = hottest.max(state[2]);
            }
        }
        let left = scene
            .chambers
            .chambers
            .first()
            .map_or(0.0, |_| water(&scene)[2]);
        println!("{hottest} K, {left} kg");
        assert!((hottest - 373.15).abs() < 2.0);
        assert!(left < before - 0.2);
        let place = scene.placed(lid).unwrap().0 - AWAY;
        assert!(place.length() < 0.6, "{place}");
    }

    #[test]
    fn a_boiler_with_a_glass_lid_explodes() {
        let (mut scene, [floor, _]) = pot(("VERRE", Fixing::Glue), 0.02);
        let mut most: f64 = 0.0;
        let mut blown = false;
        for k in 0..45 * STEPS {
            if k % 240 == 0 {
                scene.heat(floor, None);
            }
            scene.step().unwrap();
            for state in scene.chambers.states() {
                most = most.max(state[1]);
            }
            if let Some(text) = scene.take_broken() {
                println!("{:.1} s : {text}, {most} Pa", f64::from(k) / 120.0);
            }
            blown |= !scene.bursts.is_empty();
            if blown {
                break;
            }
        }
        assert!(blown && most > 1.2e5);
        for _ in 0..2 * STEPS {
            scene.step().unwrap();
        }
        println!("{:?} {:?}", scene.take_broken(), scene.chambers.lines());
        assert!(scene.chambers.states().all(|state| state[1] < 1.1e5));
    }

    #[test]
    fn a_ptfe_piston_does_not_jam_under_a_crooked_load() {
        let fall = |name: &str| {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let steel = ("ACIER", Fixing::Weld);
            let base = ("ACIER", Fixing::Anchor);
            put(&mut scene, base, [0.0, 0.0, 0.025], [0.5, 0.5, 0.05]);
            for side in [-0.225, 0.225] {
                put(&mut scene, steel, [side, 0.0, 0.55], [0.05, 0.5, 1.0]);
                put(&mut scene, steel, [0.0, side, 0.55], [0.4, 0.05, 1.0]);
            }
            let piston = put(
                &mut scene,
                (name, Fixing::Resting),
                [0.0, 0.0, 0.8],
                [0.399, 0.399, 0.1],
            );
            // Un quart de tonne sur un coin : l'air doit être comprimé d'autant.
            for _ in 0..4 * STEPS {
                let at = scene.placed(piston).unwrap().0 + DVec3::new(0.15, 0.15, 0.05);
                scene.structures.press(piston, at, -2500.0 * DVec3::Z);
                scene.step().unwrap();
            }
            only(&scene)[1] - AIR.pressure
        };
        let slick = fall("PTFE");
        println!("PTFE {slick} Pa, acier {} Pa", fall("ACIER"));
        let carried = (2500.0 + 2170.0 * 0.399 * 0.399 * 0.1 * 9.81) / 0.16;
        assert!((slick / carried - 1.0).abs() < 0.15, "{slick} {carried}");
    }

    #[test]
    fn small_boxes_and_rooms_are_found() {
        for (inner, thick) in [(0.06, 0.05), (2.4, 0.2)] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let concrete = ("BETON", Fixing::Cement);
            let (outer, at) = (inner + 2.0 * thick, 0.5 * (inner + thick));
            let middle = thick + 0.5 * inner;
            let base = ("BETON", Fixing::Anchor);
            put(
                &mut scene,
                base,
                [0.0, 0.0, 0.5 * thick],
                [outer, outer, thick],
            );
            for side in [-at, at] {
                put(
                    &mut scene,
                    concrete,
                    [side, 0.0, middle],
                    [thick, outer, inner],
                );
                put(
                    &mut scene,
                    concrete,
                    [0.0, side, middle],
                    [inner, thick, inner],
                );
            }
            put(
                &mut scene,
                concrete,
                [0.0, 0.0, middle + at],
                [outer, outer, thick],
            );
            for _ in 0..10 {
                scene.step().unwrap();
            }
            let [volume, ..] = only(&scene);
            println!("{inner} m : {volume}");
            assert!((volume / inner.powi(3) - 1.0).abs() < 0.02, "{volume}");
        }
    }

    #[test]
    fn a_chest_works_beside_a_tank() {
        let mut scene = Scene::new(Kind::Water).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        chest(&mut scene, steel, steel);
        for _ in 0..10 {
            scene.step().unwrap();
        }
        assert!((only(&scene)[0] / 0.048 - 1.0).abs() < 0.01);
    }

    /// Fait avancer `scene` de `time` (s).
    fn wait(scene: &mut Scene, time: f64) {
        for _ in 0..(time / TIME_STEP) as u32 {
            scene.step().unwrap();
        }
    }

    #[test]
    fn wood_floats_in_a_closed_tank_and_steel_stays_down() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        let floor = ("ACIER", Fixing::Anchor);
        put(&mut scene, floor, [0.0, 0.0, 0.025], [0.9, 0.9, 0.05]);
        for side in [-0.425, 0.425] {
            put(&mut scene, steel, [side, 0.0, 0.35], [0.05, 0.9, 0.6]);
            put(&mut scene, steel, [0.0, side, 0.35], [0.8, 0.05, 0.6]);
        }
        let pine = put(
            &mut scene,
            ("PIN", Fixing::Resting),
            [-0.2, 0.0, 0.15],
            [0.2; 3],
        );
        let heavy = put(
            &mut scene,
            ("ACIER", Fixing::Resting),
            [0.2, 0.0, 0.1],
            [0.1; 3],
        );
        put(&mut scene, steel, [0.0, 0.0, 0.675], [0.9, 0.9, 0.05]);
        scene.step().unwrap();
        assert_eq!(scene.chambers.chambers.len(), 1);
        scene.chambers.chambers[0].pour(0.2, false).unwrap();
        wait(&mut scene, 8.0);
        let level = scene.chambers.chambers[0].level();
        let bottom = scene.placed(pine).unwrap().0.z - 0.1;
        let share = material("PIN").density / WATER;
        println!(
            "niveau {level}, dessous du pin {bottom}, enfoncé {}",
            level - bottom
        );
        assert!(((level - bottom) / (0.2 * share) - 1.0).abs() < 0.15);
        assert!((scene.placed(heavy).unwrap().0.z - 0.1).abs() < 0.005);
    }

    #[test]
    fn water_runs_out_by_a_slit_below_its_level() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let steel = ("ACIER", Fixing::Weld);
        let floor = ("ACIER", Fixing::Anchor);
        put(&mut scene, floor, [0.0, 0.0, 0.025], [0.9, 0.9, 0.05]);
        for side in [-0.225, 0.225] {
            put(&mut scene, steel, [side, 0.0, 0.2], [0.05, 0.5, 0.3]);
        }
        put(&mut scene, steel, [0.0, 0.225, 0.2], [0.4, 0.05, 0.3]);
        // Devanture à 6 mm des côtés : 4 mm ouverts, sur deux arêtes.
        put(&mut scene, steel, [0.0, -0.281, 0.2], [0.5, 0.05, 0.3]);
        put(&mut scene, steel, [0.0, 0.0, 0.375], [0.5, 0.65, 0.05]);
        scene.step().unwrap();
        let chamber = &mut scene.chambers.chambers[0];
        chamber.pour(0.02, false).unwrap();
        let start = chamber.liquid();
        wait(&mut scene, 1.0);
        wait(&mut scene, 14.0);
        let left = scene.chambers.chambers[0].liquid();
        let [poured, there, _] = scene.flood.as_ref().unwrap().balance();
        println!("{start} puis {left} m³, rendus {poured}, au sol {there}");
        // Fente verticale : débit 0,61 · 2/3 · b · √(2g) · H^1,5, intégré sur 15 s.
        let plan = 0.182;
        let rate = 0.61 * 2.0 / 3.0 * 0.008 * (2.0 * 9.81f64).sqrt() / plan;
        let deep = ((plan / start).sqrt() + 0.5 * rate * 15.0).powi(-2);
        println!("{} m³ attendus", plan * deep);
        assert!(((start - left) / (start - plan * deep) - 1.0).abs() < 0.1);
        assert!((left + poured - start).abs() < 1.5 * DRIBBLE);
    }

    #[test]
    fn a_seal_stops_the_bounces_of_the_piston() {
        let mut scene = Scene::new(Kind::Piston).unwrap();
        let piston = *scene.objects.keys().nth(5).unwrap();
        wait(&mut scene, 1.0);
        let body = scene.structures.body(piston).unwrap();
        let mass = scene.simulation.body(body).unwrap().mass().0;
        let kick = DVec3::Z * 0.3 * mass;
        scene.simulation.apply_impulse(body, kick).unwrap();
        let mut swings = Vec::new();
        for _ in 0..6 {
            let (mut low, mut high) = (f64::INFINITY, 0.0f64);
            for _ in 0..60 {
                scene.step().unwrap();
                let z = scene.placed(piston).unwrap().0.z;
                (low, high) = (low.min(z), high.max(z));
            }
            swings.push(high - low);
        }
        println!("{swings:?}");
        assert!(swings[0] > 5e-3 && swings[5] < 0.1 * swings[0]);
    }

    #[test]
    fn two_rooms_become_one_when_the_wall_between_them_goes() {
        let (mut scene, valve) = stacked(true, false);
        for _ in 0..60 {
            scene.step().unwrap();
        }
        let before: Vec<_> = scene.chambers.states().collect();
        println!("{before:?}");
        assert_eq!(before.len(), 2);
        let place = scene.placed(valve).unwrap().0;
        scene.remove_part(valve).unwrap();
        scene.step().unwrap();
        let all: Vec<_> = scene.chambers.states().collect();
        println!("{all:?} {:?}", scene.take_broken());
        // Les gaz se mélangent, puis se détendent dans la place laissée par la plaque.
        assert_eq!(all.len(), 1);
        let over = all[0][1] - AIR.pressure;
        let sum: f64 = before.iter().map(|s| s[0] * s[1]).sum();
        let space: f64 = before.iter().map(|s| s[0]).sum();
        let due = sum / space * (space / all[0][0]).powf(1.4) - AIR.pressure;
        println!("{over} Pa pour {due}");
        assert!((over / due - 1.0).abs() < 0.02, "{over}");
        // Le trou rebouché, elles se séparent : l'air de la plaque compris, la moyenne d'avant.
        let mean = sum / space - AIR.pressure;
        put(
            &mut scene,
            ("ACIER", Fixing::Resting),
            (place - AWAY).to_array(),
            [0.2, 0.2, 0.02],
        );
        for _ in 0..30 {
            scene.step().unwrap();
        }
        let all: Vec<_> = scene.chambers.states().collect();
        println!("{all:?} {place}");
        assert_eq!(all.len(), 2);
        for state in all {
            assert!(
                ((state[1] - AIR.pressure) / mean - 1.0).abs() < 0.02,
                "{state:?}"
            );
        }
    }

    /// Une scène vide, et les morceaux d'un objet posé en son milieu.
    fn alone(gadget: &crate::objects::Gadget) -> (Scene, Vec<PartId>) {
        let mut scene = Scene::new(Kind::Mechanisms).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        for id in ids {
            scene.remove_part(id).unwrap();
        }
        let parts = scene.furnish(gadget, DVec3::ZERO).unwrap();
        (scene, parts)
    }

    #[test]
    fn a_weighted_valve_limits_the_pressure_of_a_boiler() {
        let (gadget, [floor, lid]) = crate::objects::boiler();
        let (mut scene, parts) = alone(&gadget);
        let opens = crate::objects::OPENS;
        let (mut most, mut high, mut water) = (0.0_f64, 0.0_f64, [0.0; 2]);
        let start = scene.placed(parts[lid]).unwrap().0.z;
        for k in 0..30 * STEPS {
            // Un brûleur trop fort pour une boîte fermée.
            if k % 5 == 0 {
                scene.heat(parts[floor], None);
            }
            scene.step().unwrap();
            assert_eq!(scene.take_broken(), None);
            if k == 60 {
                water[0] = scene.chambers.contents().next().unwrap().2[0];
            }
            let [_, pressure, temperature, leak] = only(&scene);
            most = most.max(pressure - AIR.pressure);
            high = high.max(scene.placed(parts[lid]).unwrap().0.z - start);
            if k % 240 == 0 {
                println!(
                    "{} s : {:.0} Pa, {:.1} C, fuite {:.1} cm2, levée au plus {:.4} m",
                    k / STEPS,
                    pressure - AIR.pressure,
                    temperature - 273.15,
                    1e4 * leak,
                    high
                );
            }
        }
        water[1] = scene.chambers.contents().next().unwrap().2[0];
        println!("au plus {most:.0} Pa pour {opens:.0}, eau {water:?} m3");
        assert!(most > 0.95 * opens && most < 1.15 * opens, "{most}");
        // De la vapeur est sortie, et le poids est resté à sa place.
        assert!(water[1] < 0.99 * water[0], "{water:?}");
        let end = scene.placed(parts[lid]).unwrap().0;
        assert!(
            (end.z - start).abs() < 0.03 && end.truncate().length() < 0.01,
            "{end}"
        );
    }

    #[test]
    #[ignore = "long : la machine à soupapes"]
    fn the_valve_engine_runs_on_steam_from_its_boiler() {
        let (mut scene, _) = alone(&crate::objects::valve_engine());
        let [_, shaft] = scene.engines().next().unwrap();
        let (mut alone, mut turns, mut fastest, mut highest) = (0, 0.0, 0.0_f64, 0.0_f64);
        // Au-delà de 70 s : un faux contact d'arête y cassait le piston.
        for step in 0..80 * STEPS {
            scene.step().unwrap();
            assert_eq!(scene.take_broken(), None);
            let speed = scene.spin(shaft, DVec3::Y).abs();
            for [_, pressure, ..] in scene.chambers.states() {
                highest = highest.max(pressure - AIR.pressure);
            }
            if scene.launched() {
                alone += 1;
                turns += speed * TIME_STEP / std::f64::consts::TAU;
            }
            if step >= 76 * STEPS {
                fastest = fastest.max(speed);
            }
        }
        println!(
            "{turns:.1} tours en {:.0} s sans démarreur, {fastest:.2} rad/s à la fin, \
             {:.0} kPa au plus",
            f64::from(alone) * TIME_STEP,
            1e-3 * highest
        );
        // Le démarreur la lance à 4 rad/s : seule la vapeur va plus vite, 50 s après lui.
        assert!(alone > 54 * STEPS && turns > 40.0, "{alone} {turns}");
        assert!(fastest > 4.8, "{fastest}");
        // La soupape de sûreté retient la chaudière.
        assert!(highest < 90e3, "{highest}");
    }

    /// Deux boîtes superposées, celle du bas sous pression, et un clapet d'acier sur le trou
    /// qui les relie. `up` : la pression est en haut. `stop` : une butée limite la levée à 1 cm.
    fn stacked(up: bool, stop: bool) -> (Scene, PartId) {
        let mut scene = Scene::new(Kind::Mechanisms).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        for id in ids {
            scene.remove_part(id).unwrap();
        }
        let steel = ("ACIER", Fixing::Weld);
        put(
            &mut scene,
            ("ACIER", Fixing::Anchor),
            [0.0, 0.0, 0.025],
            [0.5, 0.5, 0.05],
        );
        let shell = |scene: &mut Scene, z: f64| {
            for side in [-0.225, 0.225] {
                put(scene, steel, [side, 0.0, z], [0.05, 0.5, 0.3]);
                put(scene, steel, [0.0, side, z], [0.4, 0.05, 0.3]);
            }
        };
        shell(&mut scene, 0.2);
        let middle = put(&mut scene, steel, [0.0, 0.0, 0.375], [0.5, 0.5, 0.05]);
        let drill = Brush {
            form: crate::build::Form::Cylinder,
            size: DVec3::new(0.12, 0.12, 0.2),
            ..Brush::default()
        };
        let at = AWAY + DVec3::Z * 0.375;
        let tool = drill.tool().unwrap();
        (scene.hollow(middle, &drill, &tool, at, DQuat::IDENTITY))
            .unwrap()
            .unwrap();
        shell(&mut scene, 0.55);
        let rest = ("ACIER", Fixing::Resting);
        let valve = put(&mut scene, rest, [0.0, 0.0, 0.41], [0.2, 0.2, 0.02]);
        put(&mut scene, steel, [0.0, 0.0, 0.725], [0.5, 0.5, 0.05]);
        if stop {
            put(&mut scene, steel, [0.0, 0.0, 0.565], [0.1, 0.1, 0.27]);
        }
        let z = if up { 0.6 } else { 0.2 };
        scene
            .chambers
            .fill(AWAY + DVec3::new(0.12, 0.12, z), [0.0, 20e3, 293.15]);
        (scene, valve)
    }

    #[test]
    fn a_plate_on_a_hole_is_a_one_way_valve() {
        for up in [true, false] {
            let (mut scene, valve) = stacked(up, true);
            let start = scene.placed(valve).unwrap().0.z;
            let mut high: f64 = 0.0;
            for _ in 0..3 * STEPS {
                scene.step().unwrap();
                high = high.max(scene.placed(valve).unwrap().0.z - start);
            }
            let states: Vec<[f64; 4]> = scene.chambers.states().collect();
            let over: Vec<f64> = states.iter().map(|s| s[1] - AIR.pressure).collect();
            println!("en haut {up} : levée {high:.4} m, surpressions {over:.0?}");
            assert_eq!(states.len(), 2, "{states:?}");
            let gap = (over[0] - over[1]).abs();
            if up {
                // Plaqué sur son siège : rien ne passe.
                assert!(high < 1e-3 && (gap / 20e3 - 1.0).abs() < 0.02, "{gap}");
            } else {
                // Soulevé, il laisse les pressions s'égaliser, à son poids près : 6,3 kg sur
                // un trou de 12 cm.
                assert!(high > 2e-3 && gap < 6e3, "{high} {gap}");
                let all: f64 = over.iter().sum();
                assert!((all / 20e3 - 1.0).abs() < 0.05, "{all}");
            }
        }
    }
}
