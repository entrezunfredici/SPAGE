//! Les objets de l'inventaire dans la scène : les poser d'un bloc, et faire un objet de ce
//! que le joueur a construit.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use engine_core::{DQuat, DVec3, SimulationError, shape_gap};
use physics_structures::{Fixing, PartId, Support};

use super::{Aim, Drawn, Refusal, Scene, View, bounds};
use crate::build::Brush;
use crate::objects::{Gadget, MOST};
use crate::storage::{Fixings, Op};

/// Trou percé dans une pièce, dans le repère de son pinceau.
type Bore = (Brush, DVec3, DQuat);

/// Comment un morceau a été fait : de quoi refaire la pièce entière.
#[derive(Clone)]
pub(super) struct Make {
    /// Le même pour tous les morceaux d'une pièce posée, dans l'ordre de pose.
    pub serial: u64,
    /// Repère du pinceau, dans celui du morceau.
    pub origin: DVec3,
    pub turn: DQuat,
    pub holes: Arc<Vec<Bore>>,
    /// Volume de la pièce entière, en m³.
    pub volume: f64,
}

/// Fixations essayées, de la plus solide à la moins solide.
const BEST: [Fixing; 6] = [
    Fixing::Anchor,
    Fixing::Weld,
    Fixing::Bolts,
    Fixing::Cement,
    Fixing::Mortar,
    Fixing::Glue,
];

/// Où poser un objet : au point visé, si on peut y tenir debout.
fn spot(aim: Option<&Aim>, snap: bool) -> Result<DVec3, Refusal> {
    /// Pas de la grille, en m.
    const GRID: f64 = 0.05;
    let aim = aim.ok_or(Refusal::NoTarget)?;
    if aim.normal.z < 0.9 {
        return Err(Refusal::Steep);
    }
    let round = |x: f64| if snap { (x / GRID).round() * GRID } else { x };
    Ok(DVec3::new(
        round(aim.point.x),
        round(aim.point.y),
        aim.point.z,
    ))
}

/// Un assemblage montré hors de toute partie : le temps n'y passe pas.
pub struct MockUp {
    pub view: View,
    /// Rang dans l'objet de la pièce dont chaque morceau est fait.
    pub ranks: BTreeMap<PartId, usize>,
    /// Paires de pièces qui se chevauchent.
    pub overlaps: BTreeSet<(usize, usize)>,
    /// Paires de pièces qui se touchent.
    pub touching: BTreeSet<(usize, usize)>,
    /// Pourquoi un trou demandé n'a pas pu être percé.
    pub refused: Option<Refusal>,
}

/// Construit la maquette d'un objet, son milieu de base en `at`.
pub fn mock_up(gadget: &Gadget, at: DVec3) -> Result<MockUp, SimulationError> {
    let mut scene = Scene::bare()?;
    let (parts, refused) = scene.assemble(gadget, at, 0.0)?;
    let mut ranks = BTreeMap::new();
    for (rank, &part) in parts.iter().enumerate() {
        for id in scene.structures.whole(part) {
            ranks.insert(id, rank);
        }
    }
    let (mut overlaps, mut touching) = (BTreeSet::new(), BTreeSet::new());
    for (&id, &rank) in &ranks {
        let Some((position, turn)) = scene.placed(id) else {
            continue;
        };
        let shape = scene.objects[&id].shape.as_ref();
        for touch in (scene.structures).touching(&scene.simulation, shape, position, turn) {
            if let Support::Part(other) = touch.support
                && let Some(&their) = ranks.get(&other)
                && their != rank
            {
                touching.insert((rank.min(their), rank.max(their)));
            }
        }
        for (&other, &their) in &ranks {
            if their <= rank {
                continue;
            }
            let theirs = scene.objects[&other].shape.as_ref();
            if let Some((place, way)) = scene.placed(other)
                && shape_gap((shape, position, turn), (theirs, place, way))
                    .is_some_and(|(distance, _)| distance < -2e-3)
            {
                overlaps.insert((rank, their));
            }
        }
    }
    Ok(MockUp {
        view: scene.view(),
        ranks,
        overlaps,
        touching,
        refused,
    })
}

impl View {
    /// L'objet là où il serait posé.
    pub fn preview_gadget(
        &self,
        gadget: &Gadget,
        (yaw, snap): (f64, bool),
        eye: DVec3,
        direction: DVec3,
    ) -> Vec<Drawn> {
        spot(self.aim(eye, direction).as_ref(), snap)
            .map_or_else(|_| Vec::new(), |at| gadget.drawn(at, yaw))
    }
}

impl Scene {
    /// Pose un objet au point visé, tourné de `yaw` autour de la verticale.
    pub fn place_gadget(
        &mut self,
        gadget: &Gadget,
        (yaw, snap): (f64, bool),
        eye: DVec3,
        direction: DVec3,
    ) -> Result<Result<(), Refusal>, SimulationError> {
        let aim = self.aim(eye, direction);
        let at = match spot(aim.as_ref(), snap) {
            Ok(at) => at,
            Err(refusal) => return Ok(Err(refusal)),
        };
        let under = aim.and_then(|aim| aim.part);
        let turn = DQuat::from_rotation_z(yaw);
        for op in &gadget.ops {
            if let Op::Place {
                brush, position, ..
            } = op
                && !self.fits(
                    &brush.model()?,
                    at + turn * *position,
                    turn * brush.orientation(),
                    under,
                )
            {
                return Ok(Err(Refusal::Occupied));
            }
        }
        self.assemble(gadget, at, yaw)?;
        Ok(Ok(()))
    }

    /// Pose un objet qui fait partie de la scène, et non de ce que le joueur y a fait.
    pub(super) fn furnish(
        &mut self,
        gadget: &Gadget,
        at: DVec3,
    ) -> Result<Vec<PartId>, SimulationError> {
        let (parts, _) = self.assemble(gadget, at, 0.0)?;
        self.journal.clear();
        Ok(parts)
    }

    /// Pose les pièces d'un objet, sans vérifier la place. Rend un morceau de chacune, et
    /// pourquoi le premier trou refusé l'a été.
    fn assemble(
        &mut self,
        gadget: &Gadget,
        at: DVec3,
        yaw: f64,
    ) -> Result<(Vec<PartId>, Option<Refusal>), SimulationError> {
        let turn = DQuat::from_rotation_z(yaw);
        let mut parts: Vec<PartId> = Vec::new();
        let mut refused = None;
        for op in &gadget.ops {
            match op {
                Op::Place {
                    brush,
                    position,
                    fixings,
                } => {
                    let mut brush = *brush;
                    brush.angles.z += yaw;
                    let position = at + turn * *position;
                    let mut pending = self.pending(brush, brush.model()?, position);
                    let leads: Vec<Support> = (parts.iter())
                        .map(|&part| Support::Part(self.structures.whole(part)[0]))
                        .collect();
                    for contact in &mut pending.contacts {
                        // Ce qui n'est pas de l'objet tient lieu de sol.
                        let support = leads.iter().position(|lead| *lead == contact.lead);
                        let wanted = (fixings.others.iter())
                            .find(|(other, _)| *other == support)
                            .map_or(fixings.common, |(_, fixing)| *fixing);
                        contact.fixing = [wanted]
                            .into_iter()
                            .chain(BEST)
                            .find(|fixing| contact.choices.contains(fixing))
                            .unwrap_or(Fixing::Resting);
                    }
                    self.confirm(pending)?;
                    parts.extend(self.objects.keys().last());
                }
                Op::Drill {
                    brush,
                    rank,
                    position,
                    turn: way,
                } => {
                    let (position, way) = (at + turn * *position, turn * *way);
                    let done = self.repeat(Op::Drill {
                        brush: *brush,
                        rank: self.rank(Support::Part(parts[*rank])).unwrap_or(usize::MAX),
                        position,
                        turn: way,
                    })?;
                    match done {
                        // La pièce percée est faite de morceaux neufs, ajoutés à la fin.
                        Ok(()) => {
                            parts[*rank] = *self.objects.keys().last().unwrap_or(&parts[*rank]);
                        }
                        Err(refusal) => {
                            refused.get_or_insert(refusal);
                        }
                    }
                }
                Op::Motor(part) => {
                    if let Some(rank) = self.rank(Support::Part(parts[*part])) {
                        let _ = self.repeat(Op::Motor(rank))?;
                    }
                }
                Op::Engine(floor, shaft) => {
                    let ranks = [floor, shaft].map(|&k| self.rank(Support::Part(parts[k])));
                    if let [Some(floor), Some(shaft)] = ranks {
                        let _ = self.repeat(Op::Engine(floor, shaft))?;
                    }
                }
                Op::Fill(point, stock) => {
                    let _ = self.repeat(Op::Fill(at + turn * *point, *stock))?;
                }
                Op::Remove(_) | Op::Ball { .. } | Op::Torch(..) | Op::Burst(_) => {}
            }
        }
        if gadget.open {
            self.chambers.skip(&parts);
        }
        Ok((parts, refused))
    }

    /// Fait une action d'un scénario et la note ; ses rangs sont ceux de la scène.
    fn repeat(&mut self, op: Op) -> Result<Result<(), Refusal>, SimulationError> {
        let mut done = Ok(());
        let part = |scene: &Self, rank: usize| scene.objects.keys().copied().nth(rank);
        match op {
            Op::Drill {
                ref brush,
                rank,
                position,
                turn,
            } => {
                if let (Some(id), Some(tool)) = (part(self, rank), brush.tool()) {
                    done = self.hollow(id, brush, &tool, position, turn)?;
                }
            }
            Op::Motor(rank) => {
                part(self, rank).map(|id| self.drive(id));
            }
            Op::Engine(floor, shaft) => {
                if let (Some(floor), Some(shaft)) = (part(self, floor), part(self, shaft)) {
                    self.install(floor, shaft);
                }
            }
            Op::Fill(point, stock) => self.chambers.fill(point, stock),
            _ => {}
        }
        self.note(op);
        Ok(done)
    }

    /// Fait un objet de la construction visée : la pièce, et de proche en proche tout ce qui
    /// la touche ou y est fixé. Rend aussi le nombre de pièces laissées, cassées.
    pub fn capture(&self, eye: DVec3, direction: DVec3) -> Result<(Gadget, usize), &'static str> {
        let start = self.aim(eye, direction).and_then(|aim| aim.part);
        let start = start.ok_or("VISER D ABORD UNE CONSTRUCTION")?;
        if self.objects[&start].brush.is_none() {
            return Err("CE DECOR NE S ENREGISTRE PAS: VISER CE QUI A ETE CONSTRUIT");
        }
        let mut found = BTreeSet::from([start]);
        let mut next = vec![start];
        while let Some(id) = next.pop() {
            let Some((position, turn)) = self.placed(id) else {
                continue;
            };
            let shape = self.objects[&id].shape.as_ref();
            let touching = (self.structures)
                .touching(&self.simulation, shape, position, turn)
                .into_iter()
                .filter_map(|touch| match touch.support {
                    Support::Part(id) => Some(id),
                    Support::Ground => None,
                });
            for other in self.structures.group(id).into_iter().chain(touching) {
                let built = (self.objects.get(&other)).is_some_and(|o| o.brush.is_some());
                if built && found.insert(other) {
                    next.push(other);
                }
            }
        }
        // Les morceaux d'une même pièce, et leur volume.
        let mut pieces: BTreeMap<u64, (Vec<PartId>, f64)> = BTreeMap::new();
        let mut broken = 0;
        for &id in &found {
            let object = &self.objects[&id];
            match &object.make {
                Some(make) => {
                    let piece = pieces.entry(make.serial).or_default();
                    piece.0.push(id);
                    piece.1 += object.volume;
                }
                None => broken += 1,
            }
        }
        let make = |parts: &[PartId]| self.objects[&parts[0]].make.as_ref();
        let whole = |(parts, volume): &(Vec<PartId>, f64)| {
            make(parts).is_some_and(|make| (volume / make.volume - 1.0).abs() < 1e-3)
        };
        broken += pieces.values().filter(|piece| !whole(piece)).count();
        let mut pieces: Vec<Vec<PartId>> = (pieces.into_values())
            .filter(whole)
            .map(|(parts, _)| parts)
            .collect();
        if pieces.is_empty() {
            return Err("CETTE CONSTRUCTION EST CASSEE");
        }
        if pieces.len() > MOST {
            return Err("TROP DE PIECES RELIEES POUR UN SEUL OBJET");
        }
        // Les pièces percées d'abord : l'axe d'un trou se pose dans le trou.
        pieces.sort_by_key(|parts| make(parts).is_none_or(|make| make.holes.is_empty()));
        // Milieu de la base.
        let (low, high) = (pieces.iter().flatten())
            .filter_map(|id| {
                let (position, turn) = self.placed(*id)?;
                Some(bounds(self.objects[id].shape.as_ref(), position, turn))
            })
            .fold((DVec3::MAX, DVec3::MIN), |a, b| {
                (a.0.min(b.0), a.1.max(b.1))
            });
        let base = (0.5 * (low + high)).with_z(low.z);
        let number = |id: PartId| pieces.iter().position(|parts| parts.contains(&id));
        let mut ops = Vec::new();
        for (rank, parts) in pieces.iter().enumerate() {
            let object = &self.objects[&parts[0]];
            let (Some(make), Some(brush), Some((position, turn))) =
                (&object.make, object.brush, self.placed(parts[0]))
            else {
                continue;
            };
            let frame = turn * make.turn;
            let center = position + turn * make.origin - base;
            let (z, y, x) = frame.to_euler(engine_core::EulerRot::ZYX);
            let mut others: Vec<(Option<usize>, Fixing)> = Vec::new();
            for (part, support, fixing) in self.structures.fixings() {
                let ends = [Support::Part(part), support];
                let mine = |end: Support| matches!(end, Support::Part(id) if parts.contains(&id));
                let Some(other) = ends.into_iter().find(|&end| !mine(end)) else {
                    continue;
                };
                if !ends.into_iter().any(mine) || matches!(fixing, Fixing::Resting | Fixing::Whole)
                {
                    continue;
                }
                let other = match other {
                    Support::Ground => None,
                    // Notée par la seconde des deux pièces posées.
                    Support::Part(id) => match number(id) {
                        Some(other) if other < rank => Some(other),
                        _ => continue,
                    },
                };
                if others.iter().all(|(known, _)| *known != other) {
                    others.push((other, fixing));
                }
            }
            ops.push(Op::Place {
                brush: Brush {
                    angles: DVec3::new(x, y, z),
                    snap: false,
                    magnet: false,
                    ..brush
                },
                position: center,
                fixings: Fixings {
                    common: Fixing::Resting,
                    others,
                },
            });
            for (brush, at, way) in make.holes.iter() {
                ops.push(Op::Drill {
                    brush: *brush,
                    rank,
                    position: center + frame * *at,
                    turn: frame * *way,
                });
            }
        }
        for (part, backwards) in self.motors() {
            if let Some(rank) = number(part) {
                ops.extend((0..=usize::from(backwards)).map(|_| Op::Motor(rank)));
            }
        }
        for [floor, shaft] in self.engines() {
            if let (Some(floor), Some(shaft)) = (number(floor), number(shaft)) {
                ops.push(Op::Engine(floor, shaft));
            }
        }
        for (walls, point, stock) in self.chambers.contents() {
            if walls.iter().all(|&wall| number(wall).is_some()) {
                ops.push(Op::Fill(point - base, stock));
            }
        }
        let gadget = Gadget {
            name: String::new(),
            ops,
            mates: Vec::new(),
            open: false,
        };
        Ok((gadget, broken))
    }
}

/// Un cran de la molette sur un objet à poser : 15°.
pub const NOTCH: f64 = FRAC_PI_2 / 6.0;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::objects::{self, catalog};
    use crate::scene::{Kind, tests::look_at};

    /// Une scène vide.
    pub(super) fn empty() -> Scene {
        let mut scene = Scene::new(Kind::Mechanisms).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        for id in ids {
            // Noté, pour qu'un scénario la vide aussi.
            if let Some(rank) = scene.rank(Support::Part(id)) {
                scene.note(Op::Remove(rank));
                scene.remove_part(id).unwrap();
            }
        }
        scene
    }

    /// Place et orientation de chaque morceau.
    fn poses(scene: &Scene) -> Vec<(DVec3, DQuat)> {
        (scene.objects.keys())
            .map(|&id| scene.placed(id).unwrap())
            .collect()
    }

    /// Place de chaque pièce entière : le centre de son pinceau.
    fn centers(scene: &Scene) -> Vec<DVec3> {
        let mut found = BTreeMap::new();
        for (id, object) in &scene.objects {
            let (position, turn) = scene.placed(*id).unwrap();
            let make = object.make.as_ref().unwrap();
            found.insert(make.serial, position + turn * make.origin);
        }
        found.into_values().collect()
    }

    /// Chaque objet fourni : posé de biais par le joueur, il tient deux secondes sans casser ni
    /// s'effondrer, et son fichier le refait.
    #[test]
    fn every_provided_object_stands_and_fits_in_a_file() {
        std::thread::scope(|threads| {
            for entry in catalog() {
                threads.spawn(move || {
                    let gadget = &entry.gadget;
                    let name = &gadget.name;
                    assert_eq!(objects::clean(name), **name);
                    let read = Gadget::parse(&gadget.text()).unwrap();
                    assert_eq!(read.text(), gadget.text());
                    let mut scene = empty();
                    let (eye, direction) = look_at(DVec3::ZERO);
                    let how = (5.0 * NOTCH, true);
                    let view = scene.view();
                    let ghosts = view.preview_gadget(gadget, how, eye, direction);
                    assert_eq!(ghosts.len(), gadget.len());
                    let placed = scene.place_gadget(gadget, how, eye, direction).unwrap();
                    assert_eq!(placed, Ok(()), "{name}");
                    // La place est prise ; sur le chariot, il reste celle d'un autre.
                    if name != "CHARIOT" {
                        let again = scene.place_gadget(gadget, how, eye, direction).unwrap();
                        assert!(again.is_err(), "{name}");
                    }
                    let start = poses(&scene);
                    let clock = std::time::Instant::now();
                    let moves = gadget.ops.iter().any(|op| matches!(op, Op::Motor(_)))
                        || name.as_str() == "LEVIER";
                    for _ in 0..240 {
                        scene.step().unwrap();
                        assert_eq!(scene.take_broken(), None, "{name}");
                    }
                    let seconds = clock.elapsed().as_secs_f64();
                    let far = (poses(&scene).iter().zip(&start))
                        .map(|(now, then)| now.0.distance(then.0))
                        .fold(0.0, f64::max);
                    println!(
                        "{name}: {} pièces, bouge de {far:.4} m, {seconds:.2} s",
                        gadget.len()
                    );
                    assert!(moves || far < 0.03, "{name} {far}");
                    // Le scénario les refait aussi.
                    let scenario = scene.scenario(crate::settings::Precision::default());
                    let same = Scene::from_scenario(&scenario).unwrap();
                    let again = poses(&same);
                    assert_eq!(again.len(), start.len(), "{name}");
                    let off = (again.iter().zip(&start))
                        .map(|(a, b)| a.0.distance(b.0))
                        .fold(0.0, f64::max);
                    assert!(off < 1e-9, "{name} {off}");
                });
            }
        });
    }

    #[test]
    fn a_captured_construction_is_the_same_when_placed_again() {
        std::thread::scope(|threads| {
            for (gadget, count) in [
                (objects::gears().0, 1),
                (objects::engine(), 1),
                (objects::piston(2e-3), 0),
            ] {
                threads.spawn(move || {
                    let mut scene = empty();
                    let at = DVec3::new(1.0, 2.0, 0.0);
                    let (ids, _) = scene.assemble(&gadget, at, 2.0 * NOTCH).unwrap();
                    for _ in 0..30 {
                        scene.step().unwrap();
                    }
                    let target = scene.placed(ids[1]).unwrap().0;
                    let eye = target + DVec3::new(0.0, 0.0, 4.0);
                    let (mut copy, broken) = scene.capture(eye, -DVec3::Z).unwrap();
                    assert_eq!((copy.len(), broken), (gadget.len(), 0));
                    let driven = |gadget: &Gadget| {
                        let drives = |op: &&Op| matches!(op, Op::Motor(_) | Op::Engine(..));
                        gadget.ops.iter().filter(drives).count()
                    };
                    assert_eq!((driven(&copy), driven(&gadget)), (count, count));
                    let fills = |gadget: &Gadget| {
                        let fill = |op: &&Op| matches!(op, Op::Fill(..));
                        gadget.ops.iter().filter(fill).count()
                    };
                    assert_eq!(fills(&copy), fills(&gadget));
                    copy.name = "COPIE".into();
                    let copy = Gadget::parse(&copy.text()).unwrap();
                    let mut second = empty();
                    second.assemble(&copy, DVec3::ZERO, 0.0).unwrap();
                    // Mêmes places, à l'ordre des pièces et au milieu de la base près.
                    let shift = scene.placed(ids[0]).unwrap().0;
                    let nearest = |x: DVec3, all: &[DVec3]| {
                        (all.iter().map(|y| x.distance(*y))).fold(f64::MAX, f64::min)
                    };
                    let (one, two) = (centers(&scene), centers(&second));
                    let base = middle(&scene);
                    let worst = (one.iter())
                        .map(|x| nearest(*x - base + middle(&second), &two))
                        .fold(0.0, f64::max);
                    println!("{} : écart {worst:.1e} m, base {shift}", gadget.name);
                    assert_eq!(one.len(), two.len());
                    assert!(worst < 1e-6, "{worst}");
                    for _ in 0..240 {
                        second.step().unwrap();
                        assert_eq!(second.take_broken(), None);
                    }
                    // Les mêmes pièces fixées entre elles ; leurs morceaux peuvent différer.
                    let joints = |scene: &Scene| {
                        let serial = |id| scene.objects[&id].make.as_ref().unwrap().serial;
                        let fixed = scene.structures.fixings();
                        let pairs = fixed.filter_map(|(part, support, fixing)| match support {
                            Support::Part(other) if fixing != Fixing::Resting => {
                                let (a, b) = (serial(part), serial(other));
                                (a != b).then_some((a.min(b), a.max(b)))
                            }
                            _ => None,
                        });
                        pairs.collect::<BTreeSet<_>>().len()
                    };
                    assert_eq!(joints(&scene), joints(&second));
                });
            }
        });
    }

    /// Milieu de la base de tout ce qui est posé.
    fn middle(scene: &Scene) -> DVec3 {
        let (low, high) = (scene.objects.iter())
            .map(|(id, object)| {
                let (position, turn) = scene.placed(*id).unwrap();
                bounds(object.shape.as_ref(), position, turn)
            })
            .fold((DVec3::MAX, DVec3::MIN), |a, b| {
                (a.0.min(b.0), a.1.max(b.1))
            });
        (0.5 * (low + high)).with_z(low.z)
    }

    #[test]
    fn a_gadget_refuses_a_wall_and_scenery_is_not_captured() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let brick = *scene.objects.keys().next().unwrap();
        let at = scene.placed(brick).unwrap().0;
        let (eye, direction) = (at - DVec3::Y * 2.0, DVec3::Y);
        let table = catalog().remove(0).gadget;
        let how = (0.0, false);
        let placed = scene.place_gadget(&table, how, eye, direction).unwrap();
        assert_eq!(placed, Err(Refusal::Steep));
        assert!(scene.capture(eye, direction).is_err());
        assert!(scene.capture(eye, -DVec3::Z).is_err());
    }

    #[test]
    fn a_bad_object_file_is_refused() {
        let good = catalog().remove(0).gadget.text();
        assert!(Gadget::parse(&good).is_ok());
        for bad in [
            String::new(),
            good.replace("OBJET", "SCENARIO"),
            good.replace("nom\tTABLE", "nom\t"),
            good.clone() + "moteur\t99\n",
            good.clone() + "explosion\t0\t0\t0\n",
            good.clone() + "machine\t0\t5\n",
            "SPAGE OBJET 1\nnom\tRIEN\n".into(),
        ] {
            assert!(Gadget::parse(&bad).is_err(), "{bad}");
        }
    }
}
