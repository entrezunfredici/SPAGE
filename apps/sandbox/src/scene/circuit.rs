//! Le courant dans les pièces posées, dans toutes les scènes. Rien ne relie les pièces entre
//! elles que leurs contacts : une pièce de `BATTERIE` pousse le courant, les métaux qui se
//! touchent le conduisent et chauffent, le reste isole. Voir
//! `.agents/knowledge/physics/electromagnetism/circuits.md`.

use std::collections::{BTreeMap, BTreeSet};

use engine_core::{DQuat, DVec3, SimulationError};
use physics_electromagnetism::{
    Battery, Branch, Conductor, ElectricError, constriction, contact_voltage, solve,
};
use physics_structures::{Fixing, Material, PartId, Support};

use super::{AMBIENT, Drawn, Fires, Mesh, Object, Scene, TIME_STEP, Visual, bounds, burst, pile};
use crate::build::{Brush, Form, model};

/// La matière qui pousse le courant, le long du plus grand côté de la pièce.
pub const BATTERY: &str = "BATTERIE";
/// Pas entre deux calculs des courants, et entre deux recherches des contacts.
const EVERY: u64 = 12;
/// Déplacement (m) et rotation (rad) à partir desquels les contacts sont cherchés à nouveau.
const MOVED: f64 = 5e-4;
/// Force d'un boulon ou d'un clou sur son contact, en N : ordre de grandeur.
const CLAMPED: f64 = 5e3;
/// Force la plus petite d'un contact, en N.
const LIGHTEST: f64 = 0.1;
/// Dureté d'un métal, en résistances à la traction (Tabor).
const HARDNESS: f64 = 3.0;
/// Distance (m) sous laquelle deux contacts d'une barre sont le même point, et épaisseur du
/// bout d'une batterie qui sert de borne.
const SAME: f64 = 1e-3;
const POLE: f64 = 5e-3;
/// Résistance (Ω) d'une soudure ou d'un appui au même point : presque rien.
const JOINED: f64 = 1e-9;
/// Courant (A) sous lequel rien ne passe.
const NOTHING: f64 = 1e-3;
/// Échange avec l'air (W/(m²·K)) et émissivité, comme pour le feu.
const TO_AIR: f64 = 15.0;
const EMISSIVITY: f64 = 0.9;
const STEFAN: f64 = 5.670_374e-8;
/// Écart entre deux électrons dessinés, en m.
const SPACING: f64 = 0.09;

/// Une pièce traversée : une barre droite, le long de son plus grand côté.
struct Bar {
    name: &'static str,
    /// Aucun pour une batterie.
    metal: Option<Conductor>,
    /// Direction du plus grand côté et milieu, dans son repère.
    axis: DVec3,
    middle: DVec3,
    /// Longueur (m), section (m²), surface (m²) et masse (kg).
    length: f64,
    section: f64,
    surface: f64,
    mass: f64,
    hardness: f64,
    pose: (DVec3, DQuat),
    /// Hauteur du dessus au-dessus du milieu.
    top: f64,
    /// Chaleur de fusion déjà reçue, en J.
    melted: f64,
    /// Chaleur produite, en W, et courant le plus fort, en A.
    power: f64,
    current: f64,
    /// Température de sa surface, en K.
    heat: f64,
    /// Places des nœuds le long de l'axe, et courant entre un nœud et le suivant.
    nodes: Vec<f64>,
    between: Vec<f64>,
}

impl Bar {
    fn new(object: &Object, pose: (DVec3, DQuat)) -> Option<Self> {
        let material = object.visual.material?;
        let metal = Conductor::measured(material.name)
            .or_else(|| (material.family.metallic()).then(Conductor::unknown_metal));
        if metal.is_none() && material.name != BATTERY {
            return None;
        }
        let (low, high) = bounds(&*object.shape, DVec3::ZERO, DQuat::IDENTITY);
        let size = high - low;
        let axis = if size.x >= size.y && size.x >= size.z {
            DVec3::X
        } else if size.y >= size.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let length = size.dot(axis);
        Some(Self {
            name: material.name,
            metal,
            axis,
            middle: 0.5 * (low + high),
            length,
            section: object.volume / length,
            surface: burst::panels(&*object.shape).area(),
            mass: object.mass,
            hardness: HARDNESS * material.strength.tension,
            top: 0.0,
            pose,
            melted: 0.0,
            power: 0.0,
            current: 0.0,
            heat: AMBIENT,
            nodes: Vec::new(),
            between: Vec::new(),
        })
    }

    /// Place d'un point du monde le long de la barre, depuis son milieu.
    fn along(&self, x: DVec3) -> f64 {
        let (position, turn) = self.pose;
        let place = (turn.inverse() * (x - position) - self.middle).dot(self.axis);
        place.clamp(-0.5 * self.length, 0.5 * self.length)
    }

    /// Point du monde à cette place, juste au-dessus de la pièce.
    fn above(&self, place: f64) -> DVec3 {
        let (position, turn) = self.pose;
        position + turn * (self.middle + self.axis * place) + DVec3::Z * self.top
    }
}

/// Contact entre deux pièces : leurs places le long de chacune.
struct Link {
    parts: [PartId; 2],
    places: [f64; 2],
    area: f64,
    /// Force (N) ; aucune si la matière est continue ou soudée.
    force: Option<f64>,
    /// Fois que le courant a élargi la tache, qui reste soudée ensuite.
    wider: f64,
}

#[derive(Default)]
pub struct Circuit {
    steps: u64,
    bars: BTreeMap<PartId, Bar>,
    links: Vec<Link>,
    batteries: BTreeMap<PartId, Battery>,
    /// Où étaient les pièces qui conduisent à la dernière recherche des contacts.
    poses: BTreeMap<PartId, (DVec3, DQuat)>,
    /// Avance des électrons dessinés, en m.
    drift: f64,
    /// Dernière pièce coupée par le courant.
    cut: Option<&'static str>,
}

/// Une branche du réseau : ce qui la porte.
#[derive(Clone, Copy)]
enum Place {
    /// Entre le nœud de ce rang et le suivant.
    Bar(PartId, usize),
    Link(usize),
}

impl Circuit {
    /// Range les contacts en nœuds sur chaque barre.
    fn sort(&mut self) {
        for (id, bar) in &mut self.bars {
            let mut nodes: Vec<f64> = if bar.metal.is_none() {
                // Les deux bornes, même sans contact.
                vec![-0.5 * bar.length, 0.5 * bar.length]
            } else {
                (self.links.iter())
                    .flat_map(|link| [0, 1].map(|k| (link.parts[k], link.places[k])))
                    .filter(|(part, _)| part == id)
                    .map(|(_, place)| place)
                    .collect()
            };
            nodes.sort_by(f64::total_cmp);
            nodes.dedup_by(|b, a| *b - *a < SAME);
            bar.between = vec![0.0; nodes.len().saturating_sub(1)];
            bar.nodes = nodes;
        }
    }

    /// Courants de toutes les branches, `heat` donnant la température d'une pièce (K).
    fn settle(&mut self, heat: impl Fn(PartId) -> f64) -> Result<(), ElectricError> {
        let mut first = BTreeMap::new();
        let mut count = 0;
        for (&id, bar) in &self.bars {
            first.insert(id, count);
            count += bar.nodes.len();
        }
        let mut places = Vec::new();
        let mut branches = Vec::new();
        for (&id, bar) in &self.bars {
            for k in 0..bar.between.len() {
                let (resistance, emf) = match (&bar.metal, self.batteries.get(&id)) {
                    (Some(metal), _) => {
                        let length = bar.nodes[k + 1] - bar.nodes[k];
                        let t = heat(id).min(metal.melting_point());
                        (metal.resistance(t, length, bar.section), 0.0)
                    }
                    (None, Some(battery)) if !battery.dead() => {
                        (battery.resistance(), battery.emf())
                    }
                    _ => continue,
                };
                places.push(Place::Bar(id, k));
                branches.push(Branch {
                    ends: [first[&id] + k, first[&id] + k + 1],
                    resistance,
                    emf,
                });
            }
        }
        // Tension que chaque contact supporte avant de fondre.
        let mut limits = Vec::new();
        for (rank, link) in self.links.iter().enumerate() {
            let node = |k: usize| {
                let nodes = &self.bars[&link.parts[k]].nodes;
                let gap = |i: &usize| (nodes[*i] - link.places[k]).abs();
                let near = (0..nodes.len()).min_by(|a, b| gap(a).total_cmp(&gap(b)));
                near.map(|i| first[&link.parts[k]] + i)
            };
            let (Some(a), Some(b)) = (node(0), node(1)) else {
                continue;
            };
            // Une borne de batterie a les propriétés du plomb.
            let sides = link.parts.map(|id| {
                let bar = &self.bars[&id];
                let lead = || Conductor::measured("PLOMB");
                let metal = bar
                    .metal
                    .or_else(lead)
                    .unwrap_or(Conductor::unknown_metal());
                let t = if bar.metal.is_some() {
                    heat(id)
                } else {
                    AMBIENT
                };
                (metal, t.min(metal.melting_point()), bar.hardness)
            });
            let resistance = match link.force {
                None => JOINED,
                Some(force) => {
                    let hardness = sides[0].2.min(sides[1].2);
                    let rho = sides.map(|(metal, t, _)| metal.resistivity(t));
                    constriction(rho, force, hardness, link.area)? / link.wider
                }
            };
            let melts = sides.map(|(metal, ..)| metal.melting_point());
            let hottest = melts[0].min(melts[1]);
            let t = sides[0].1.max(sides[1].1);
            limits.push((branches.len(), contact_voltage(hottest, t).max(0.05)));
            places.push(Place::Link(rank));
            branches.push(Branch {
                ends: [a, b],
                resistance: resistance.max(JOINED),
                emf: 0.0,
            });
        }
        // Un contact trop chargé fond et s'élargit : sa tension redescend.
        let mut flow = solve(count, &branches)?;
        for _ in 0..20 {
            let mut worst = 1.0f64;
            for &(i, limit) in &limits {
                let excess = (flow.currents[i] * branches[i].resistance).abs() / limit;
                if excess > 1.01
                    && let Place::Link(rank) = places[i]
                {
                    worst = worst.max(excess);
                    branches[i].resistance /= excess;
                    self.links[rank].wider *= excess;
                }
            }
            if worst <= 1.01 {
                break;
            }
            flow = solve(count, &branches)?;
        }
        for (id, bar) in &mut self.bars {
            (bar.power, bar.current, bar.heat) = (0.0, 0.0, heat(*id));
            bar.between.fill(0.0);
        }
        for ((place, branch), current) in places.iter().zip(&branches).zip(flow.currents) {
            // Un reste d'arrondi n'est pas un courant.
            let current = if current.abs() < 1e-6 { 0.0 } else { current };
            let power = branch.resistance * current * current;
            let (parts, share): (&[PartId], f64) = match place {
                Place::Bar(id, k) => {
                    let bar = self.bars.get_mut(id).expect("barre du réseau");
                    bar.between[*k] = current;
                    bar.current = bar.current.max(current.abs());
                    (&[*id], power)
                }
                Place::Link(rank) => (&self.links[*rank].parts, 0.5 * power),
            };
            for id in parts {
                self.bars.get_mut(id).expect("barre du réseau").power += share;
            }
        }
        Ok(())
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        for (id, battery) in &self.batteries {
            let Some(bar) = self.bars.get(id) else {
                continue;
            };
            let current = bar.between.first().copied().unwrap_or(0.0);
            let volts = battery.emf() - battery.resistance() * current;
            let state = if battery.dead() {
                "DETRUITE: SON ACIDE A BOUILLI"
            } else if battery.level() == 0.0 {
                "VIDE"
            } else if current.abs() < NOTHING {
                "AUCUNE BOUCLE FERMEE, PAS DE COURANT"
            } else if volts < 0.3 * battery.emf() {
                "COURT CIRCUIT: ELLE CHAUFFE PLUS QUE LE RESTE"
            } else {
                "ELLE DEBITE"
            };
            lines.push(format!(
                "BATTERIE {:.1} V: {current:.0} A SOUS {volts:.1} V, CHARGE {:.0} %, {:.0} C",
                battery.emf(),
                100.0 * battery.level(),
                battery.temperature() - 273.15
            ));
            lines.push(state.into());
        }
        let mut live: Vec<&Bar> = (self.bars.values())
            .filter(|bar| bar.metal.is_some() && bar.current > NOTHING)
            .collect();
        live.sort_by(|a, b| b.power.total_cmp(&a.power));
        for bar in live.iter().take(4) {
            let guess = match bar.metal {
                Some(metal) if metal.estimated() => " (RESISTANCE ESTIMEE)",
                _ => "",
            };
            lines.push(format!(
                "{}: {:.0} A, RECOIT {:.0} W, SURFACE A {:.0} C{guess}",
                bar.name,
                bar.current,
                bar.power,
                bar.heat - 273.15
            ));
        }
        if let Some(name) = self.cut {
            lines.push(format!("{name}: FONDU PAR LE COURANT, CIRCUIT COUPE"));
        }
        lines
    }

    /// Bornes des batteries, et électrons, qui vont du moins au plus par l'extérieur.
    pub fn drawn(&self) -> Vec<Drawn> {
        let mut drawn = Vec::new();
        let mut put = |position, orientation, mesh, scale, color| {
            drawn.push(Drawn {
                position,
                orientation,
                visual: Visual {
                    mesh,
                    scale,
                    color,
                    opacity: 1.0,
                    material: None,
                },
            });
        };
        for id in self.batteries.keys() {
            let Some(bar) = self.bars.get(id) else {
                continue;
            };
            for (side, color) in [(-1.0, [0.10, 0.20, 0.75]), (1.0, [0.85, 0.10, 0.10])] {
                let at = bar.above(side * 0.42 * bar.length) + DVec3::Z * 0.004;
                put(at, bar.pose.1, Mesh::Sphere, DVec3::splat(0.02), color);
            }
        }
        for bar in self.bars.values().filter(|bar| bar.metal.is_some()) {
            for (k, current) in bar.between.iter().enumerate() {
                if current.abs() < NOTHING {
                    continue;
                }
                let [from, to] = [bar.nodes[k], bar.nodes[k + 1]];
                let offset = (-current.signum() * self.drift).rem_euclid(SPACING);
                let mut place = from + offset;
                while place < to {
                    let color = [0.98, 0.90, 0.20];
                    let at = bar.above(place) + DVec3::Z * 0.006;
                    put(
                        at,
                        DQuat::IDENTITY,
                        Mesh::Sphere,
                        DVec3::splat(0.008),
                        color,
                    );
                    place += SPACING;
                }
            }
        }
        drawn
    }

    /// Courant débité par la première batterie, en A.
    #[cfg(test)]
    pub fn supplied(&self) -> f64 {
        let bar = self
            .batteries
            .keys()
            .next()
            .and_then(|id| self.bars.get(id));
        bar.and_then(|bar| bar.between.first().copied())
            .unwrap_or(0.0)
    }
}

impl Scene {
    /// Fait passer le courant, chauffe ce qu'il traverse et retire ce qu'il fait fondre.
    pub(super) fn electrify(&mut self) -> Result<(), SimulationError> {
        let is_battery = |o: &Object| o.visual.material.is_some_and(|m| m.name == BATTERY);
        if !self.objects.values().any(is_battery) {
            if !self.circuit.bars.is_empty() {
                let cut = self.circuit.cut;
                self.circuit = Circuit::default();
                self.circuit.cut = cut;
            }
            return Ok(());
        }
        if self.circuit.steps.is_multiple_of(EVERY) {
            let poses = self.conductors();
            if self.rewired(&poses) {
                self.wire(poses);
            }
            let fire = &self.fire;
            let surface = |id| fire.as_ref().and_then(|f| f.surface(id)).unwrap_or(AMBIENT);
            if let Err(error) = self.circuit.settle(surface) {
                for bar in self.circuit.bars.values_mut() {
                    (bar.power, bar.current) = (0.0, 0.0);
                    bar.between.fill(0.0);
                }
                self.broken = Some(format!("COURANT: {error}"));
            }
        }
        self.circuit.steps += 1;
        self.circuit.drift = (self.circuit.drift + 0.25 * TIME_STEP).rem_euclid(SPACING);
        for (id, battery) in &mut self.circuit.batteries {
            if let Some(current) = self.circuit.bars.get(id).and_then(|b| b.between.first()) {
                battery.advance(*current, TIME_STEP);
            }
        }
        self.warm_up()
    }

    /// Les pièces qui conduisent, et où elles sont.
    fn conductors(&self) -> BTreeMap<PartId, (DVec3, DQuat)> {
        (self.objects.iter())
            .filter(|(_, o)| {
                let conducts = |m: &Material| m.family.metallic() || m.name == BATTERY;
                o.visual.material.is_some_and(conducts)
            })
            .filter_map(|(&id, _)| Some((id, self.placed(id)?)))
            .collect()
    }

    /// Vrai si une pièce qui conduit a bougé, ou si l'une est venue ou partie.
    fn rewired(&self, now: &BTreeMap<PartId, (DVec3, DQuat)>) -> bool {
        let old = &self.circuit.poses;
        old.len() != now.len()
            || now.iter().any(|(id, (position, turn))| {
                old.get(id).is_none_or(|(x, q)| {
                    position.distance(*x) > MOVED || turn.angle_between(*q) > MOVED
                })
            })
    }

    /// Une pièce traversée, à la place `pose`.
    fn bar(&self, id: PartId, pose: (DVec3, DQuat)) -> Option<Bar> {
        let object = self.objects.get(&id)?;
        let mut bar = Bar::new(object, pose)?;
        let (_, high) = bounds(&*object.shape, pose.0, pose.1);
        bar.top = high.z - (pose.0 + pose.1 * bar.middle).z;
        bar.melted = self.circuit.bars.get(&id).map_or(0.0, |old| old.melted);
        Some(bar)
    }

    /// Suit les contacts à partir des batteries, de proche en proche.
    fn wire(&mut self, poses: BTreeMap<PartId, (DVec3, DQuat)>) {
        let mut bars = BTreeMap::new();
        let mut reached = Vec::new();
        for (&id, &pose) in &poses {
            if let Some(bar) = self.bar(id, pose).filter(|bar| bar.metal.is_none()) {
                bars.insert(id, bar);
                reached.push(id);
            }
        }
        let fixings: BTreeMap<(PartId, PartId), Fixing> = (self.structures.fixings())
            .filter_map(|(part, support, fixing)| match support {
                Support::Part(other) => Some(((part.min(other), part.max(other)), fixing)),
                Support::Ground => None,
            })
            .collect();
        let old = std::mem::take(&mut self.circuit.links);
        let mut links = Vec::new();
        let mut done = BTreeSet::new();
        while let Some(id) = reached.pop() {
            let shape = &*self.objects[&id].shape;
            let (position, turn) = poses[&id];
            let touches = (self.structures).touching(&self.simulation, shape, position, turn);
            done.insert(id);
            for touch in touches {
                let Support::Part(other) = touch.support else {
                    continue;
                };
                // Un contact déjà vu de l'autre côté ne compte qu'une fois.
                if done.contains(&other) {
                    continue;
                }
                let Some(pose) = poses.get(&other) else {
                    continue;
                };
                let new = (!bars.contains_key(&other)).then(|| self.bar(other, *pose));
                let bar = &bars[&id];
                let far = match &new {
                    Some(Some(bar)) => bar,
                    Some(None) => continue,
                    None => &bars[&other],
                };
                let force = match fixings.get(&(id.min(other), id.max(other))) {
                    Some(Fixing::Weld | Fixing::Whole) => None,
                    // La colle, le mortier et le ciment isolent.
                    Some(Fixing::Glue | Fixing::Mortar | Fixing::Cement) => continue,
                    Some(Fixing::Bolts | Fixing::Nails) => Some(CLAMPED),
                    // Posée : au plus le poids de la plus légère.
                    _ => Some((9.81 * bar.mass.min(far.mass)).max(LIGHTEST)),
                };
                let places = [bar.along(touch.center()), far.along(touch.center())];
                // Le boîtier d'une batterie isole, sauf à ses deux bouts.
                let insulated = [bar, far].iter().zip(places).any(|(bar, place)| {
                    bar.metal.is_none() && place.abs() < 0.5 * bar.length - POLE
                });
                if insulated {
                    continue;
                }
                // Toujours dans le même ordre, pour retrouver l'ancien contact.
                let (mut parts, mut places) = ([id, other], places);
                if other < id {
                    parts.reverse();
                    places.reverse();
                }
                let wider = old.iter().find(|link| {
                    link.parts == parts && (0..2).all(|k| (link.places[k] - places[k]).abs() < SAME)
                });
                links.push(Link {
                    parts,
                    places,
                    area: touch.area(),
                    force,
                    wider: wider.map_or(1.0, |link| link.wider),
                });
                if let Some(Some(bar)) = new {
                    bars.insert(other, bar);
                    reached.push(other);
                }
            }
        }
        let circuit = &mut self.circuit;
        circuit.batteries.retain(|id, _| bars.contains_key(id));
        for (&id, bar) in bars.iter().filter(|(_, bar)| bar.metal.is_none()) {
            if !circuit.batteries.contains_key(&id)
                && let Ok(battery) = Battery::new(
                    pile::car_battery(),
                    bar.length,
                    bar.section,
                    bar.mass,
                    AMBIENT,
                )
            {
                circuit.batteries.insert(id, battery);
            }
        }
        (circuit.bars, circuit.links) = (bars, links);
        circuit.poses = poses;
        circuit.sort();
    }

    /// Donne aux pièces la chaleur du courant ; à leur fusion, elles la gardent jusqu'à
    /// couler, et le circuit se coupe.
    fn warm_up(&mut self) -> Result<(), SimulationError> {
        let mut gone = Vec::new();
        let hot: Vec<PartId> = (self.circuit.bars.iter())
            .filter(|(_, bar)| bar.metal.is_some() && bar.power > 0.0)
            .map(|(id, _)| *id)
            .collect();
        for id in hot {
            if (self.fire.as_ref()).is_none_or(|fire| fire.surface(id).is_none()) {
                // Un courant qui ne chauffe presque pas ne vaut pas un suivi.
                let bar = &self.circuit.bars[&id];
                if bar.power < bar.surface {
                    continue;
                }
                let (Some(near), area) = (self.near(id), bar.surface) else {
                    continue;
                };
                (self.fire)
                    .get_or_insert_with(|| Fires::new(None).with_haste(self.haste))
                    .follow(&near, || area);
            }
            let Some(fire) = &mut self.fire else { continue };
            let bar = self.circuit.bars.get_mut(&id).expect("pièce du circuit");
            let (Some(metal), Some(surface)) = (bar.metal, fire.surface(id)) else {
                continue;
            };
            let melting = metal.melting_point();
            // La chaleur des pièces va plus vite qu'en vrai ; la batterie, non.
            let hasty = self.haste * TIME_STEP;
            if surface < melting {
                fire.draw(id, -bar.power * hasty);
                continue;
            }
            let lost = bar.surface
                * (TO_AIR * (melting - AMBIENT)
                    + EMISSIVITY * STEFAN * (melting.powi(4) - AMBIENT.powi(4)));
            fire.draw(id, -bar.power.min(lost) * hasty);
            bar.melted += (bar.power - lost).max(0.0) * hasty;
            if bar.melted >= metal.melting_heat() * bar.mass {
                gone.push((id, bar.name));
            }
        }
        for (id, name) in gone {
            self.circuit.cut = Some(name);
            self.remove_part(id)?;
        }
        Ok(())
    }
}

/// La scène `circuit` : une batterie, deux rails de cuivre et une barre d'inox qui rougit ; à
/// côté, une barre de plomb et une de cuivre à poser en travers.
pub fn pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    [
        (BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("CUIVRE", [0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("ACIER INOX", [0.0, -0.35, 0.036], [0.40, 0.012, 0.012]),
        ("PLOMB", [0.7, -0.6, 0.01], [0.40, 0.02, 0.02]),
        ("CUIVRE", [0.7, -0.9, 0.015], [0.40, 0.03, 0.03]),
    ]
    .into_iter()
    .map(|(name, center, size)| {
        let material = Material::named(name).expect("matériau de la table");
        let size = DVec3::from_array(size);
        let shape = model(Form::Block, size, 6)?;
        Ok(super::Spawn {
            position: DVec3::from_array(center),
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            mass: material.density * shape.volume,
            model: shape,
            color: material.color,
            material,
            // Pour pouvoir les prendre comme modèle.
            brush: Some(Brush {
                size,
                material,
                ..Brush::default()
            }),
        })
    })
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Kind, Spawn};

    fn run(scene: &mut Scene, seconds: f64) {
        for _ in 0..(seconds / TIME_STEP) as u32 {
            scene.step().unwrap();
        }
    }

    fn find(scene: &Scene, name: &str) -> Vec<PartId> {
        (scene.objects.iter())
            .filter(|(_, o)| o.visual.material.is_some_and(|m| m.name == name))
            .map(|(id, _)| *id)
            .collect()
    }

    fn put(scene: &mut Scene, name: &str, center: [f64; 3], size: [f64; 3]) {
        let material = Material::named(name).unwrap();
        let model = model(Form::Block, DVec3::from_array(size), 6).unwrap();
        let spawn = Spawn {
            position: DVec3::from_array(center),
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            mass: material.density * model.volume,
            model,
            color: material.color,
            material,
            brush: None,
        };
        scene.add(spawn, &[]).unwrap();
    }

    /// Le circuit de départ : le courant suit la loi d'Ohm, la barre rougit, et l'enlever
    /// coupe tout.
    #[test]
    fn a_steel_bar_glows_and_removing_it_stops_the_current() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        run(&mut scene, 0.2);
        let start = scene.circuit.supplied();
        println!("{:#?}", scene.circuit.lines());
        assert!((500.0..2000.0).contains(&start), "{start}");
        run(&mut scene, 8.0);
        let bar = find(&scene, "ACIER INOX")[0];
        let t = scene.fire.as_ref().unwrap().surface(bar).unwrap();
        let hot = scene.circuit.supplied();
        println!("{t} K {:#?}", scene.circuit.lines());
        // La puissance perdue par la barre est celle qu'elle reçoit.
        let live = &scene.circuit.bars[&bar];
        let lost =
            live.surface * (15.0 * (t - AMBIENT) + 0.9 * STEFAN * (t.powi(4) - AMBIENT.powi(4)));
        assert!(
            (lost / live.power - 1.0).abs() < 0.03,
            "{lost} {}",
            live.power
        );
        assert!(t > 1100.0 && t < 1672.0 && hot < start);
        scene.remove_part(bar).unwrap();
        run(&mut scene, 0.2);
        assert_eq!(scene.circuit.supplied(), 0.0);
        assert!(scene.circuit.lines()[1].contains("AUCUNE BOUCLE"));
    }

    /// Une barre de plomb à la place de l'inox : un fusible. Le cuivre des rails tient.
    #[test]
    fn a_lead_bar_melts_like_a_fuse() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        let steel = find(&scene, "ACIER INOX")[0];
        scene.remove_part(steel).unwrap();
        put(
            &mut scene,
            "PLOMB",
            [0.0, -0.35, 0.036],
            [0.40, 0.012, 0.012],
        );
        run(&mut scene, 0.2);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.supplied() > 1000.0);
        run(&mut scene, 6.0);
        println!("{:#?}", scene.circuit.lines());
        assert_eq!(
            (find(&scene, "PLOMB").len(), find(&scene, "CUIVRE").len()),
            (1, 3)
        );
        assert_eq!(scene.circuit.supplied(), 0.0);
        assert!(scene.circuit.lines().last().unwrap().contains("PLOMB"));
    }

    /// Le bois, la colle et le boîtier isolent ; la soudure conduit.
    #[test]
    fn insulators_stop_the_current() {
        for (name, flows) in [("PIN", false), ("VERRE", false), ("ARGENT", true)] {
            let mut scene = Scene::new(Kind::Circuit).unwrap();
            let steel = find(&scene, "ACIER INOX")[0];
            scene.remove_part(steel).unwrap();
            put(&mut scene, name, [0.0, -0.35, 0.041], [0.40, 0.02, 0.02]);
            run(&mut scene, 0.2);
            assert_eq!(scene.circuit.supplied() > 100.0, flows, "{name}");
        }
        // Une barre contre le milieu de la batterie ne touche aucune borne.
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        put(
            &mut scene,
            "CUIVRE",
            [0.0, -1.3005, 0.05],
            [0.1, 0.03, 0.03],
        );
        run(&mut scene, 0.2);
        let bars = find(&scene, "CUIVRE");
        assert_eq!((bars.len(), scene.circuit.bars.len()), (4, 4));
        assert!(!scene.circuit.bars.contains_key(bars.last().unwrap()));
    }

    /// Deux batteries bout à bout font deux fois la tension.
    #[test]
    fn batteries_add_up() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        for x in [-0.1255, 0.1255] {
            put(&mut scene, BATTERY, [x, -2.0, 0.1], [0.25, 0.17, 0.20]);
        }
        run(&mut scene, 0.2);
        let circuit = &scene.circuit;
        assert_eq!((circuit.links.len(), circuit.bars.len()), (1, 2));
        assert!(circuit.supplied().abs() < 1e-6);
        assert!((pile::car_battery() - 12.25).abs() < 0.05);
        // Refermées par trois barres : la même loi d'Ohm avec le double de tension.
        for (x, name) in [(-0.2660, "CUIVRE"), (0.2660, "CUIVRE")] {
            put(&mut scene, name, [x, -1.75, 0.015], [0.03, 0.67, 0.03]);
        }
        put(
            &mut scene,
            "ACIER INOX",
            [0.0, -1.5, 0.036],
            [0.64, 0.012, 0.012],
        );
        run(&mut scene, 0.1);
        let circuit = &scene.circuit;
        let current = circuit.supplied();
        let heat: f64 = circuit.bars.values().map(|bar| bar.power).sum();
        let given = 2.0 * pile::car_battery() * current;
        println!("{:#?}", circuit.lines());
        // La chaleur dans les batteries est comptée avec le reste.
        assert!(
            current > 500.0 && (heat / given - 1.0).abs() < 1e-6,
            "{heat} {given}"
        );
    }

    /// Coût d'un pas avec cent pièces d'acier en tas mobile, avec et sans batterie.
    #[test]
    #[ignore = "mesure, à lancer en release"]
    fn circuit_cost() {
        for battery in [false, true] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            for k in 0..100 {
                let [x, y, z] = [k % 5, k / 5 % 5, k / 25].map(f64::from);
                let at = [2.0 + 0.21 * x, 0.21 * y, 0.3 + 0.22 * z];
                put(&mut scene, "ACIER", at, [0.2, 0.2, 0.2]);
            }
            if battery {
                put(&mut scene, BATTERY, [2.0, -1.0, 0.1], [0.25, 0.17, 0.20]);
            }
            let clock = std::time::Instant::now();
            let mut worst = 0.0f64;
            for _ in 0..240 {
                let step = std::time::Instant::now();
                scene.electrify().unwrap();
                worst = worst.max(step.elapsed().as_secs_f64());
                scene.step().unwrap();
            }
            println!(
                "batterie {battery} : {:.2} ms par pas, courant au pire {:.2} ms",
                1e3 * clock.elapsed().as_secs_f64() / 240.0,
                1e3 * worst
            );
        }
    }

    /// Un pont de cuivre épais : court-circuit, la batterie bout la première.
    #[test]
    #[ignore = "long : deux minutes simulées"]
    fn a_short_circuit_ruins_the_battery() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        put(&mut scene, "CUIVRE", [0.0, -0.8, 0.046], [0.40, 0.03, 0.03]);
        run(&mut scene, 0.2);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.lines()[1].contains("COURT CIRCUIT"));
        run(&mut scene, 120.0);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.lines()[1].contains("DETRUITE"));
    }
}
