//! Ce que l'atelier modélise : des pièces, leurs trous et leurs liaisons. Aucune physique
//! ici ; l'assemblage devient un objet de l'inventaire ([`Gadget`]).

use std::collections::{BTreeMap, BTreeSet};

use engine_core::{DMat3, DQuat, DVec3};
use glam::EulerRot;
use physics_structures::Fixing;

use crate::build::{Brush, Form};
use crate::objects::{Gadget, MOST, Mate};
use crate::storage::{Fixings, Op};

/// Un clic à moins de cette distance du milieu d'une face le vise, en m.
const SNAP: f64 = 0.03;

/// Un trou d'une pièce, dans le repère de celle-ci.
#[derive(Debug, Clone, Copy)]
pub struct Hole {
    /// Forme et dimensions de ce qui a été enlevé.
    pub tool: Brush,
    pub position: DVec3,
    pub turn: DQuat,
}

/// Une pièce : sa forme, sa matière et sa place.
#[derive(Debug, Clone)]
pub struct Part {
    pub brush: Brush,
    pub position: DVec3,
    pub holes: Vec<Hole>,
    /// Scellée au sol.
    pub grounded: bool,
}

impl Part {
    pub fn new(mut brush: Brush) -> Self {
        // La grille et l'attraction sont des aides de pose, pas des propriétés de la pièce.
        brush.snap = false;
        brush.magnet = false;
        Self {
            brush,
            position: DVec3::ZERO,
            holes: Vec::new(),
            grounded: false,
        }
    }

    /// Retient un trou donné dans le repère de la scène.
    fn bored(&mut self, tool: Brush, position: DVec3, turn: DQuat) {
        let back = self.orientation().inverse();
        self.holes.push(Hole {
            tool,
            position: back * (position - self.position),
            turn: back * turn,
        });
    }

    pub fn orientation(&self) -> DQuat {
        self.brush.orientation()
    }

    pub fn turn_to(&mut self, orientation: DQuat) {
        let (z, y, x) = orientation.to_euler(EulerRot::ZYX);
        self.brush.angles = DVec3::new(x, y, z);
    }

    /// Sommets de la pièce dans la scène ; pour une sphère, les six bouts de ses axes.
    pub fn vertices(&self) -> Vec<DVec3> {
        let Ok(model) = self.brush.model() else {
            return Vec::new();
        };
        let turn = self.orientation();
        if self.brush.form == Form::Sphere {
            let radius = 0.5 * self.brush.size.x;
            return [DVec3::X, DVec3::Y, DVec3::Z]
                .into_iter()
                .flat_map(|axis| [axis, -axis])
                .map(|axis| self.position + axis * radius)
                .collect();
        }
        (model.parts.iter())
            .flat_map(|part| part.vertices.iter().map(move |&v| part.center + v))
            .map(|v| self.position + turn * v)
            .collect()
    }

    /// Coins de la boîte qui la contient, d'axes ceux de la scène.
    pub fn bounds(&self) -> (DVec3, DVec3) {
        bounds(&self.vertices(), self.position)
    }

    /// Milieu de la face qui passe par `point`, de normale `normal` ; le point lui-même si
    /// aucun sommet n'est dans ce plan.
    pub fn face_center(&self, point: DVec3, normal: DVec3) -> DVec3 {
        let across = normal.any_orthonormal_vector();
        let up = normal.cross(across);
        let seen = |v: DVec3| DVec3::new((v - point).dot(across), (v - point).dot(up), 0.0);
        let face: Vec<DVec3> = (self.vertices().into_iter())
            .filter(|&v| (v - point).dot(normal).abs() <= 1e-6)
            .map(seen)
            .collect();
        if face.len() < 3 {
            return point;
        }
        let (low, high) = bounds(&face, DVec3::ZERO);
        let middle = 0.5 * (low + high);
        point + across * middle.x + up * middle.y
    }

    /// Ses axes dans la scène, par un point et une direction : le sien s'il est rond ou
    /// régulier, et ceux de ses trous.
    pub fn axes(&self) -> Vec<(DVec3, DVec3)> {
        let turn = self.orientation();
        let mut axes = Vec::new();
        let regular = matches!(
            self.brush.form,
            Form::Cylinder | Form::Prism | Form::Pyramid
        ) || (self.brush.form == Form::Custom
            && self.brush.outline.lathe().is_some());
        if regular {
            axes.push((self.position, turn * DVec3::Z));
        }
        for hole in &self.holes {
            axes.push((
                self.position + turn * hole.position,
                turn * hole.turn * DVec3::Z,
            ));
        }
        axes
    }

    /// L'axe le plus proche de ce point.
    fn axis_near(&self, point: DVec3) -> Option<(DVec3, DVec3)> {
        let apart = |&(origin, way): &(DVec3, DVec3)| (point - origin).reject_from(way).length();
        (self.axes().into_iter()).min_by(|a, b| apart(a).total_cmp(&apart(b)))
    }
}

/// Coins de la boîte qui contient ces points ; `alone` s'il n'y en a aucun.
fn bounds(points: &[DVec3], alone: DVec3) -> (DVec3, DVec3) {
    let mut found = points.iter();
    let Some(&first) = found.next() else {
        return (alone, alone);
    };
    found.fold((first, first), |(low, high), &v| (low.min(v), high.max(v)))
}

/// La rotation la plus courte qui porte la direction `from` sur `to`.
fn swing(from: DVec3, to: DVec3) -> DQuat {
    let (from, to) = (from.normalize(), to.normalize());
    if from.dot(to) < -1.0 + 1e-9 {
        // Opposées : un demi-tour, autour d'un axe du repère si possible.
        let axis = [DVec3::Z, DVec3::X, DVec3::Y]
            .into_iter()
            .map(|axis| axis.reject_from(from))
            .find(|axis| axis.length() > 0.5)
            .expect("un des trois axes est loin de `from`");
        return DQuat::from_axis_angle(axis.normalize(), std::f64::consts::PI);
    }
    DQuat::from_rotation_arc(from, to)
}

/// Des pièces et leurs liaisons.
#[derive(Debug, Clone, Default)]
pub struct Design {
    pub parts: Vec<Part>,
    /// Par paire de rangs, le plus petit d'abord.
    pub links: BTreeMap<(usize, usize), Fixing>,
    /// Contraintes gardées, points dans le repère de l'assemblage.
    pub mates: Vec<Mate>,
    /// Moteurs, machines et remplissages d'un objet rouvert, gardés tels quels.
    pub extras: Vec<Op>,
}

impl Design {
    /// Ajoute une pièce, posée à côté de l'assemblage, sa base à sa hauteur. Rend son rang.
    pub fn add(&mut self, mut part: Part) -> Result<usize, &'static str> {
        if self.parts.len() >= MOST {
            return Err("TROP DE PIECES DANS L OBJET");
        }
        let (low, _) = part.bounds();
        let at = part.position;
        part.position = match self.bounds() {
            Some((min, max)) => DVec3::new(
                max.x + 0.1 + (at.x - low.x),
                0.5 * (min.y + max.y),
                min.z + (at.z - low.z),
            ),
            None => DVec3::new(0.0, 0.0, at.z - low.z),
        };
        self.parts.push(part);
        Ok(self.parts.len() - 1)
    }

    pub fn remove(&mut self, rank: usize) {
        if rank >= self.parts.len() {
            return;
        }
        self.parts.remove(rank);
        let moved = |k: usize| if k > rank { k - 1 } else { k };
        self.links = std::mem::take(&mut self.links)
            .into_iter()
            .filter(|&((a, b), _)| a != rank && b != rank)
            .map(|((a, b), fixing)| ((moved(a), moved(b)), fixing))
            .collect();
        self.mates.retain(|m| m.child != rank && m.parent != rank);
        for mate in &mut self.mates {
            (mate.child, mate.parent) = (moved(mate.child), moved(mate.parent));
        }
        let kept = |k: usize| (k != rank).then(|| moved(k));
        self.extras = std::mem::take(&mut self.extras)
            .into_iter()
            .filter_map(|op| match op {
                Op::Motor(part) => kept(part).map(Op::Motor),
                Op::Engine(floor, shaft) => Some(Op::Engine(kept(floor)?, kept(shaft)?)),
                other => Some(other),
            })
            .collect();
    }

    pub fn bounds(&self) -> Option<(DVec3, DVec3)> {
        self.parts
            .iter()
            .map(Part::bounds)
            .reduce(|(a, b), (c, d)| (a.min(c), b.max(d)))
    }

    /// La pièce et toutes celles qui la suivent, de proche en proche.
    fn followers(&self, rank: usize) -> BTreeSet<usize> {
        let mut found = BTreeSet::from([rank]);
        loop {
            let before = found.len();
            for mate in &self.mates {
                if found.contains(&mate.parent) {
                    found.insert(mate.child);
                }
            }
            if found.len() == before {
                return found;
            }
        }
    }

    /// Déplace d'un bloc la pièce et celles qui la suivent : le point `from` va en `to`, et
    /// tout tourne de `turn` autour de lui. Les contraintes que ce mouvement ne respecte
    /// pas sont rompues ; rend leur nombre.
    fn carry(&mut self, rank: usize, turn: DQuat, from: DVec3, to: DVec3) -> usize {
        let moved = self.followers(rank);
        let map = |x: DVec3| to + turn * (x - from);
        for &k in &moved {
            let part = &mut self.parts[k];
            part.position = map(part.position);
            if turn != DQuat::IDENTITY {
                part.turn_to(turn * part.orientation());
            }
        }
        let before = self.mates.len();
        self.mates.retain_mut(|mate| {
            if !moved.contains(&mate.child) {
                return true;
            }
            let (point, way) = (map(mate.point), turn * mate.way);
            if !moved.contains(&mate.parent) {
                // Deux faces glissent l'une sur l'autre ; un axe coulisse et tourne.
                let by = point - mate.point;
                let off = if mate.axis {
                    by.reject_from(mate.way).length()
                } else {
                    by.dot(mate.way).abs()
                };
                if off > 1e-6 || way.dot(mate.way) < 1.0 - 1e-9 {
                    return false;
                }
            }
            (mate.point, mate.way) = (point, way);
            true
        });
        before - self.mates.len()
    }

    pub fn shift(&mut self, rank: usize, by: DVec3) -> usize {
        self.carry(rank, DQuat::IDENTITY, DVec3::ZERO, by)
    }

    /// Tourne la pièce sur elle-même, autour d'une direction de la scène.
    pub fn turn(&mut self, rank: usize, axis: DVec3, angle: f64) -> usize {
        let at = self.parts[rank].position;
        self.carry(rank, DQuat::from_axis_angle(axis, angle), at, at)
    }

    /// Détache la pièce de celles qu'elle suit ; rend le nombre de contraintes ôtées.
    pub fn free(&mut self, rank: usize) -> usize {
        let before = self.mates.len();
        self.mates.retain(|mate| mate.child != rank);
        before - self.mates.len()
    }

    /// Met la pièce à sa nouvelle place et garde la contrainte qui l'y a mise.
    fn settle(&mut self, mate: Mate, turn: DQuat, position: DVec3) {
        // Qui suivait la pièce déplacée ne peut pas en être aussi suivi.
        if self.followers(mate.child).contains(&mate.parent) {
            self.free(mate.parent);
        }
        let from = self.parts[mate.child].position;
        self.carry(mate.child, turn, from, position);
        self.mates.retain(|old| {
            (old.child, old.parent, old.axis) != (mate.child, mate.parent, mate.axis)
        });
        self.mates.push(mate);
    }

    /// La liaison entre deux pièces, s'il y en a une.
    pub fn link(&self, a: usize, b: usize) -> Option<Fixing> {
        self.links.get(&(a.min(b), a.max(b))).copied()
    }

    pub fn set_link(&mut self, a: usize, b: usize, fixing: Fixing) {
        self.links.insert((a.min(b), a.max(b)), fixing);
    }

    /// Passe à la liaison suivante que les deux matières acceptent. Rend la nouvelle.
    pub fn cycle_link(&mut self, a: usize, b: usize) -> Fixing {
        let [first, second] = [a, b].map(|k| self.parts[k].brush.material);
        let choices: Vec<Fixing> = (Fixing::ALL.into_iter())
            .filter(|f| *f == Fixing::Resting || f.joins(first, Some(second)))
            .collect();
        let current = self.link(a, b).unwrap_or(Fixing::Resting);
        let rank = choices.iter().position(|&f| f == current).unwrap_or(0);
        let next = choices[(rank + 1) % choices.len()];
        self.set_link(a, b, next);
        next
    }

    /// Plaque la face visée de la première pièce contre celle de la seconde : les faces se
    /// regardent et leurs milieux, ou le point visé, coïncident. Si les deux pièces sont
    /// déjà sur le même axe, perpendiculaire à la face, seule la distance change.
    pub fn mate_faces(
        &mut self,
        (moving, point, normal): (usize, DVec3, DVec3),
        (still, against, facing): (usize, DVec3, DVec3),
    ) -> Result<(), &'static str> {
        if moving == still {
            return Err("IL FAUT DEUX PIECES DIFFERENTES");
        }
        let part = &self.parts[moving];
        let from = part.face_center(point, normal);
        let turn = swing(normal, -facing);
        let mut to = self.parts[still].face_center(against, facing);
        if (to - against).length() > SNAP {
            to = against;
        }
        // Un axe commun aux deux pièces, perpendiculaire à la face, reste commun.
        let along = |&(_, way): &(DVec3, DVec3)| way.normalize().dot(facing).abs() > 1.0 - 1e-9;
        let theirs: Vec<_> = self.parts[still].axes().into_iter().filter(along).collect();
        let shared = (part.axes().into_iter().filter(along)).find(|&(origin, _)| {
            (theirs.iter()).any(|&(other, _)| (origin - other).reject_from(facing).length() <= 1e-6)
        });
        let position = match shared {
            Some((origin, _)) => {
                let seen = origin + turn * (from - origin);
                origin + turn * (part.position - origin) + facing * (to - seen).dot(facing)
            }
            None => to + turn * (part.position - from),
        };
        let mate = Mate {
            child: moving,
            parent: still,
            axis: false,
            point: to,
            way: facing.normalize(),
        };
        self.settle(mate, turn, position);
        Ok(())
    }

    /// Met un axe de la première pièce, le plus proche du point visé, sur un axe de la
    /// seconde. La pièce garde sa place le long de l'axe.
    pub fn mate_axes(
        &mut self,
        (moving, point): (usize, DVec3),
        (still, against): (usize, DVec3),
    ) -> Result<(), &'static str> {
        if moving == still {
            return Err("IL FAUT DEUX PIECES DIFFERENTES");
        }
        const NONE: &str = "CETTE PIECE N A NI AXE NI TROU";
        let (origin, way) = self.parts[moving].axis_near(point).ok_or(NONE)?;
        let (onto, mut along) = self.parts[still].axis_near(against).ok_or(NONE)?;
        if way.dot(along) < 0.0 {
            along = -along;
        }
        let turn = swing(way, along);
        let part = &self.parts[moving];
        let kept = onto + (origin - onto).project_onto(along);
        let position = kept + turn * (part.position - origin);
        let mate = Mate {
            child: moving,
            parent: still,
            axis: true,
            point: onto,
            way: along.normalize(),
        };
        self.settle(mate, turn, position);
        Ok(())
    }

    /// Ajoute à la pièce un trou de la forme de `tool`, au point visé.
    pub fn drill(
        &mut self,
        rank: usize,
        tool: &Brush,
        point: DVec3,
        normal: DVec3,
    ) -> Result<(), &'static str> {
        let part = &mut self.parts[rank];
        if part.brush.form == Form::Sphere {
            return Err("UNE SPHERE NE SE PERCE PAS");
        }
        let mut tool = *tool;
        tool.snap = false;
        let shape = tool.tool().ok_or("UN TROU NE PEUT PAS ETRE SPHERIQUE")?;
        let center = part.face_center(point, normal);
        let at = if (center - point).length() <= SNAP {
            center
        } else {
            point
        };
        let turn = tool.drilling(normal);
        let position = tool.sunk(&shape, turn, at, normal);
        let back = part.orientation().inverse();
        part.holes.push(Hole {
            tool,
            position: back * (position - part.position),
            turn: back * turn,
        });
        Ok(())
    }

    /// L'objet que font ces pièces, ses places données depuis `base`.
    fn gadget_from(&self, name: &str, base: DVec3) -> Gadget {
        let mut ops = Vec::new();
        for (rank, part) in self.parts.iter().enumerate() {
            let mut others: Vec<(Option<usize>, Fixing)> = (self.links.iter())
                .filter(|&(&(_, b), &fixing)| b == rank && fixing != Fixing::Resting)
                .map(|(&(a, _), &fixing)| (Some(a), fixing))
                .collect();
            if part.grounded {
                others.push((None, Fixing::Anchor));
            }
            let position = part.position - base;
            ops.push(Op::Place {
                brush: part.brush,
                position,
                fixings: Fixings {
                    common: Fixing::Resting,
                    others,
                },
            });
            // Percée avant que les suivantes n'entrent dans ses trous.
            let turn = part.orientation();
            for hole in &part.holes {
                ops.push(Op::Drill {
                    brush: hole.tool,
                    rank,
                    position: position + turn * hole.position,
                    turn: turn * hole.turn,
                });
            }
        }
        Gadget {
            name: name.into(),
            ops,
            mates: (self.mates.iter())
                .map(|&mate| Mate {
                    point: mate.point - base,
                    ..mate
                })
                .collect(),
            open: true,
        }
    }

    /// L'assemblage tel qu'il est dessiné, pour sa maquette.
    pub fn drawing(&self) -> Gadget {
        self.gadget_from("ESSAI", DVec3::ZERO)
    }

    /// L'objet à enregistrer : le milieu de sa base est à l'origine.
    pub fn gadget(&self, name: &str) -> Gadget {
        let base = (self.bounds()).map_or(DVec3::ZERO, |(low, high)| {
            DVec3::new(0.5 * (low.x + high.x), 0.5 * (low.y + high.y), low.z)
        });
        let mut gadget = self.gadget_from(name, base);
        gadget.ops.extend(self.extras.iter().map(|op| match *op {
            Op::Fill(point, stock) => Op::Fill(point - base, stock),
            ref other => other.clone(),
        }));
        // Une fois posé, il peut enfermer de l'air ou de l'eau.
        gadget.open = false;
        gadget
    }

    /// Rouvre un objet de l'inventaire.
    pub fn open(gadget: &Gadget) -> Self {
        let mut design = Self {
            mates: gadget.mates.clone(),
            ..Self::default()
        };
        for op in &gadget.ops {
            match op {
                Op::Place {
                    brush,
                    position,
                    fixings,
                } => {
                    let rank = design.parts.len();
                    let mut part = Part::new(*brush);
                    part.position = *position;
                    for &(support, fixing) in &fixings.others {
                        match support {
                            _ if fixing == Fixing::Resting => {}
                            Some(other) => design.set_link(other, rank, fixing),
                            None => part.grounded = true,
                        }
                    }
                    design.parts.push(part);
                }
                Op::Drill {
                    brush,
                    rank,
                    position,
                    turn,
                } => {
                    if let Some(part) = design.parts.get_mut(*rank) {
                        part.bored(*brush, *position, *turn);
                    }
                }
                Op::Motor(_) | Op::Engine(..) | Op::Fill(..) => design.extras.push(op.clone()),
                _ => {}
            }
        }
        design
    }
}

/// La pièce d'un fichier de la bibliothèque : une seule pose et ses trous.
pub fn part_of(gadget: &Gadget) -> Option<Part> {
    let mut found: Option<(Part, DVec3)> = None;
    for op in &gadget.ops {
        match op {
            Op::Place {
                brush, position, ..
            } if found.is_none() => found = Some((Part::new(*brush), *position)),
            Op::Drill {
                brush,
                position,
                turn,
                ..
            } => {
                let (part, center) = found.as_mut()?;
                // La pièce est lue à l'origine : sa place dans le fichier en est ôtée.
                part.bored(*brush, *position - *center, *turn);
            }
            _ => return None,
        }
    }
    found.map(|(part, _)| part)
}

/// Une pièce seule, pour la bibliothèque.
pub fn part_gadget(part: &Part, name: &str) -> Gadget {
    let mut alone = part.clone();
    alone.position = DVec3::ZERO;
    alone.grounded = false;
    let design = Design {
        parts: vec![alone],
        ..Design::default()
    };
    design.gadget_from(name, DVec3::ZERO)
}

/// Repère dont `z` est `normal`, pour montrer un point visé sur une surface.
pub fn across(normal: DVec3) -> DQuat {
    let side = normal.any_orthonormal_vector();
    DQuat::from_mat3(&DMat3::from_cols(side, normal.cross(side), normal)).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::outline::Outline;
    use crate::scene::mock_up;
    use physics_structures::MATERIALS;

    fn block(size: [f64; 3]) -> Part {
        Part::new(Brush {
            size: DVec3::from_array(size),
            ..Brush::default()
        })
    }

    fn rod(wide: f64, long: f64) -> Part {
        Part::new(Brush {
            form: Form::Cylinder,
            size: DVec3::new(wide, wide, long),
            ..Brush::default()
        })
    }

    fn close(a: DVec3, b: DVec3) -> bool {
        (a - b).length() <= 1e-9
    }

    fn material(name: &str) -> &'static physics_structures::Material {
        MATERIALS.iter().find(|m| m.name == name).unwrap()
    }

    /// Un plateau et un axe à côté.
    fn plate_and_axle() -> Design {
        let mut design = Design::default();
        design.add(block([0.6, 0.4, 0.05])).unwrap();
        design.add(rod(0.05, 0.4)).unwrap();
        design
    }

    /// Un plateau et un pied couché à côté, qu'on met debout dessous.
    fn table() -> Design {
        let mut design = Design::default();
        design.add(block([0.6, 0.4, 0.05])).unwrap();
        design.add(block([0.05, 0.05, 0.4])).unwrap();
        design.turn(1, DVec3::Y, std::f64::consts::FRAC_PI_2);
        design
    }

    #[test]
    fn two_faces_are_pressed_together_middle_on_middle() {
        let mut design = table();
        design.shift(0, DVec3::Z);
        // Le bout du pied couché contre le dessous du plateau.
        let leg = design.parts[1].position;
        let end = (leg + DVec3::X * 0.2, DVec3::X);
        let under = DVec3::new(0.01, -0.01, design.parts[0].position.z - 0.025);
        design
            .mate_faces((1, end.0, end.1), (0, under, -DVec3::Z))
            .unwrap();
        let leg = &design.parts[1];
        let top = design.parts[0].position.z - 0.025;
        assert!(
            close(leg.position, DVec3::new(0.0, 0.0, top - 0.2)),
            "{}",
            leg.position
        );
        assert!(close(leg.orientation() * DVec3::Z, DVec3::Z));
        // Loin du milieu, c'est le point visé qui sert.
        let far = DVec3::new(0.25, 0.15, top);
        let end = leg.position + DVec3::Z * 0.2;
        design
            .mate_faces((1, end, DVec3::Z), (0, far, -DVec3::Z))
            .unwrap();
        assert!(close(design.parts[1].position, far - DVec3::Z * 0.2));
    }

    #[test]
    fn an_axle_goes_into_a_hole_and_stays_there_when_a_face_is_pressed() {
        let mut design = Design::default();
        design.add(block([0.4, 0.4, 0.1])).unwrap();
        design.add(rod(0.1, 0.5)).unwrap();
        design.turn(1, DVec3::X, std::f64::consts::FRAC_PI_2);
        let tool = rod(0.1, 0.1).brush;
        // Un trou près du milieu s'y centre.
        let top = design.parts[0].position + DVec3::new(0.02, 0.0, 0.05);
        design.drill(0, &tool, top, DVec3::Z).unwrap();
        let hole = design.parts[0].position + design.parts[0].holes[0].position;
        assert!(close(
            hole.with_z(0.0),
            design.parts[0].position.with_z(0.0)
        ));
        let side = design.parts[1].position;
        design.mate_axes((1, side), (0, top)).unwrap();
        let axle = &design.parts[1];
        assert!(close(
            axle.position.with_z(0.0),
            design.parts[0].position.with_z(0.0)
        ));
        assert!((axle.orientation() * DVec3::Z).z.abs() > 1.0 - 1e-9);
        // Son bout au ras du dessous : il ne quitte pas l'axe, même visé de travers.
        let end = axle.position - DVec3::Z * 0.25 + DVec3::X * 0.04;
        let under = design.parts[0].position + DVec3::new(0.15, 0.1, -0.05);
        design
            .mate_faces((1, end, -DVec3::Z), (0, under, DVec3::Z))
            .unwrap();
        let axle = &design.parts[1];
        assert!(close(
            axle.position.with_z(0.0),
            design.parts[0].position.with_z(0.0)
        ));
        let low = axle.bounds().0.z;
        assert!((low - under.z).abs() <= 1e-9, "{low}");
    }

    #[test]
    fn a_mated_part_follows_and_is_released_when_pulled_away() {
        let mut design = table();
        design.shift(0, DVec3::Z);
        let end = (design.parts[1].position + DVec3::X * 0.2, DVec3::X);
        let under = design.parts[0].position - DVec3::Z * 0.025;
        design
            .mate_faces((1, end.0, end.1), (0, under, -DVec3::Z))
            .unwrap();
        // Le plateau emmène le pied, en translation comme en rotation.
        let gap = design.parts[1].position - design.parts[0].position;
        assert_eq!(design.shift(0, DVec3::new(0.3, 0.0, 0.2)), 0);
        assert!(close(
            design.parts[1].position - design.parts[0].position,
            gap
        ));
        design.turn(0, DVec3::X, std::f64::consts::FRAC_PI_2);
        let turned = design.parts[1].position - design.parts[0].position;
        assert!(close(
            turned,
            DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2) * gap
        ));
        design.turn(0, DVec3::X, -std::f64::consts::FRAC_PI_2);
        // Le pied glisse contre le plateau ; l'en écarter rompt la contrainte.
        assert_eq!(design.shift(1, DVec3::X * 0.01), 0);
        assert_eq!(design.shift(1, -DVec3::Z * 0.01), 1);
        assert!(design.mates.is_empty());
    }

    #[test]
    fn two_parts_mated_to_each_other_do_not_go_round_in_circles() {
        let mut design = plate_and_axle();
        let top = design.parts[0].position;
        let side = design.parts[1].position;
        design
            .drill(0, &rod(0.05, 0.1).brush, top + DVec3::Z * 0.025, DVec3::Z)
            .unwrap();
        design.mate_axes((1, side), (0, top)).unwrap();
        design
            .mate_axes((0, design.parts[0].position), (1, design.parts[1].position))
            .unwrap();
        assert_eq!(design.mates.len(), 1);
        assert_eq!(design.mates[0].child, 0);
    }

    #[test]
    fn a_saved_object_reopens_with_its_parts_and_constraints() {
        let mut design = plate_and_axle();
        design.parts[0].grounded = true;
        let top = design.parts[0].position;
        design
            .drill(0, &rod(0.05, 0.1).brush, top + DVec3::Z * 0.025, DVec3::Z)
            .unwrap();
        design
            .mate_axes((1, design.parts[1].position), (0, top))
            .unwrap();
        design.set_link(0, 1, Fixing::Glue);
        design.extras.push(Op::Motor(1));
        let text = design.gadget("TOUPIE").text();
        let again = Design::open(&Gadget::parse(&text).unwrap());
        assert_eq!(again.gadget("TOUPIE").text(), text);
        assert_eq!((again.parts.len(), again.mates.len()), (2, 1));
        assert!(again.parts[0].grounded && again.parts[0].holes.len() == 1);
        assert!(Gadget::parse(&(text + "contrainte\t0\t7\taxe\t0\t0\t0\t0\t0\t1\n")).is_err());
    }

    #[test]
    fn removing_a_part_keeps_the_links_of_the_others() {
        let mut design = Design::default();
        for _ in 0..3 {
            design.add(block([0.1; 3])).unwrap();
        }
        design.set_link(0, 1, Fixing::Glue);
        design.set_link(2, 0, Fixing::Weld);
        design.remove(1);
        assert_eq!(design.link(0, 1), Some(Fixing::Weld));
        assert_eq!(design.links.len(), 1);
    }

    #[test]
    fn the_links_offered_are_those_the_materials_accept() {
        let mut design = Design::default();
        design.add(block([0.1; 3])).unwrap();
        design.add(block([0.1; 3])).unwrap();
        for part in &mut design.parts {
            part.brush.material = material("PIN");
        }
        let mut seen = vec![design.cycle_link(0, 1)];
        while seen.last() != Some(&Fixing::Resting) {
            seen.push(design.cycle_link(0, 1));
        }
        assert!(seen.contains(&Fixing::Glue) && !seen.contains(&Fixing::Weld));
    }

    #[test]
    fn a_saved_object_reads_back_and_stands_on_the_ground() {
        let mut design = table();
        design.parts[0].brush.material = material("PIN");
        design.parts[1].brush.material = material("PIN");
        design.shift(0, DVec3::new(2.0, 1.0, 3.0));
        let top = design.parts[0].position;
        let end = design.parts[1].position + DVec3::X * 0.2;
        design
            .mate_faces((1, end, DVec3::X), (0, top - DVec3::Z * 0.025, -DVec3::Z))
            .unwrap();
        design.set_link(0, 1, Fixing::Glue);
        let gadget = design.gadget("GUERIDON");
        let read = Gadget::parse(&gadget.text()).unwrap();
        assert_eq!(read.len(), 2);
        let lowest = (read.drawn(DVec3::ZERO, 0.0).iter())
            .map(|d| d.position.z)
            .fold(f64::INFINITY, f64::min);
        // Le pied, long de 0,4 m, repose sur le sol.
        assert!((lowest - 0.2).abs() <= 1e-9, "{lowest}");
        let mock = mock_up(&design.drawing(), DVec3::Z).unwrap();
        assert_eq!(mock.ranks.len(), 2);
        assert!(mock.overlaps.is_empty() && mock.touching.contains(&(0, 1)));
    }

    #[test]
    fn a_drilled_and_turned_part_is_kept_in_the_library() {
        let lathe = crate::outline::Lathe {
            sections: vec![[300, 300, 100], [150, 150, 100]],
            bore: 50,
        };
        let outline = Outline::turned(lathe).unwrap();
        let mut wheel = Part::new(Brush {
            form: Form::Custom,
            size: outline.size(),
            outline,
            ..Brush::default()
        });
        wheel.brush.angles.x = 0.5;
        let mut design = Design::default();
        design.add(wheel).unwrap();
        let part = &design.parts[0];
        let flat = part.position + part.orientation() * DVec3::new(0.1, 0.0, 0.0);
        let normal = part.orientation() * DVec3::Z;
        design
            .drill(0, &rod(0.03, 0.05).brush, flat, normal)
            .unwrap();
        let text = part_gadget(&design.parts[0], "ROUE").text();
        let part = part_of(&Gadget::parse(&text).unwrap()).unwrap();
        assert_eq!(part.holes.len(), 1);
        assert!(close(
            part.holes[0].position,
            design.parts[0].holes[0].position
        ));
        assert!(close(
            part.orientation() * DVec3::X,
            design.parts[0].orientation() * DVec3::X
        ));
        let mock = mock_up(&design.drawing(), DVec3::Z).unwrap();
        assert_eq!(mock.refused, None);
        assert!(mock.ranks.len() > 1);
    }

    #[test]
    fn an_axle_is_centred_in_the_bore_of_a_turned_part() {
        let lathe = crate::outline::Lathe {
            sections: vec![[300, 300, 100]],
            bore: 100,
        };
        let outline = Outline::turned(lathe).unwrap();
        let mut design = Design::default();
        design
            .add(Part::new(Brush {
                form: Form::Custom,
                size: outline.size(),
                outline,
                ..Brush::default()
            }))
            .unwrap();
        let mut scene = crate::scene::Scene::bare().unwrap();
        let wheel = design.drawing();
        let top = DVec3::new(0.0, 0.0, 0.1);
        let eye = DVec3::new(0.02, 0.0, 2.0);
        scene
            .place_gadget(&wheel, (0.0, false), eye, top - eye)
            .unwrap()
            .unwrap();
        // Visé de travers dans le trou, l'axe s'y centre.
        let mut axle = rod(0.1, 0.1).brush;
        axle.magnet = true;
        let pending = scene.prepare(&axle, eye, top - eye).unwrap().unwrap();
        assert!(
            pending.lines().iter().any(|l| l.contains("AXE CENTRE")),
            "{:?}",
            pending.lines()
        );
    }

    #[test]
    fn two_parts_in_one_another_are_reported() {
        let mut design = Design::default();
        design.add(block([0.2; 3])).unwrap();
        design.add(block([0.2; 3])).unwrap();
        design.parts[1].position = design.parts[0].position + DVec3::X * 0.1;
        let mock = mock_up(&design.drawing(), DVec3::Z).unwrap();
        assert!(mock.overlaps.contains(&(0, 1)));
    }
}
