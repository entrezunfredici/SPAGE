//! Les liaisons mécaniques, faites de contacts : un axe rond libre dans un trou percé est
//! un pivot, un bloc entre des rails est une glissière. Rien ne lie les pièces entre elles
//! que leurs appuis et leur frottement.
//!
//! Ici se trouve ce qui aide à les construire et à les entraîner : l'axe qui se centre dans un
//! trou, le moteur, le brûleur. Les mécanismes tout faits sont dans `objects.rs`.

use std::f64::consts::TAU;
use std::sync::Arc;

use engine_core::{DQuat, DVec3, SimulationError};
use physics_structures::{PartId, Support};

use super::{Object, REACH, Refusal, Scene, TIME_STEP, assemble::Make, bounds};
use crate::build::{Brush, Form};

/// Jeu laissé entre un axe et son trou, sur le diamètre, en m.
const PLAY: f64 = 1e-3;
/// Distance d'un trou à laquelle l'axe visé s'y centre, en m.
const NEAR: f64 = 0.05;

/// Trou rond percé dans une pièce.
#[derive(Debug, Clone, Copy)]
struct Hole {
    /// Morceau de la pièce percée qui porte le trou.
    part: PartId,
    /// Milieu du trou et direction de son axe, dans le repère de ce morceau.
    center: DVec3,
    axis: DVec3,
    diameter: f64,
    /// Longueur dans la matière.
    length: f64,
    /// Le côté fermé, le long de l'axe ; aucun pour un trou débouchant.
    bottom: Option<f64>,
}

/// Le même trou, dans le monde.
#[derive(Debug, Clone, Copy)]
pub struct Socket {
    pub part: PartId,
    center: DVec3,
    pub axis: DVec3,
    diameter: f64,
    length: f64,
    bottom: Option<f64>,
}

/// Moteur posé sur une pièce : il la fait tourner autour de son axe, en prenant appui sur
/// le monde. Il pousse jusqu'à sa vitesse, sans jamais freiner : une pièce entraînée plus
/// vite par autre chose tourne en roue libre.
#[derive(Debug, Clone, Copy)]
struct Motor {
    part: PartId,
    /// Dans le repère de la pièce ; son sens est celui de la rotation.
    axis: DVec3,
    push: Push,
}

/// Couple d'un moteur, en N·m : le dernier donné, et la part acquise contre ce qui résiste.
#[derive(Debug, Clone, Copy, Default)]
struct Push {
    torque: f64,
    held: f64,
}

/// Couple au plus (N·m) et vitesse (rad/s) d'un moteur.
pub const TORQUE: f64 = 400.0;
pub const SPEED: f64 = 4.0;

/// Une machine à vapeur : son brûleur et son démarreur.
#[derive(Debug, Clone, Copy)]
struct Engine {
    floor: PartId,
    shaft: PartId,
    burner: bool,
    /// Pas que le démarreur a encore à faire ; aucun tant que l'eau ne bout pas.
    starter: Option<u32>,
}

/// Pas du démarreur : 4 s.
const START: u32 = 480;
/// Pas entre deux coups de brûleur.
const BURN: u64 = 10;
/// Surpression (Pa) d'une chaudière fermée avant de lancer sa machine.
const READY: f64 = 60e3;
/// Vitesse au-dessus de laquelle le régulateur coupe le brûleur, en rad/s : 62 tr/min.
const GOVERNED: f64 = 6.5;

#[derive(Debug, Default)]
pub struct Drives {
    holes: Vec<Hole>,
    motors: Vec<Motor>,
    engines: Vec<Engine>,
    steps: u64,
}

/// En tours par minute.
fn rpm(speed: f64) -> f64 {
    speed * 60.0 / TAU
}

/// L'axe rond visé dans un trou, s'il y entre : le pinceau tourné et ajusté au trou, le
/// centre de la pièce et le trou. Un cylindre du diamètre du trou perd [`PLAY`].
pub fn seat(
    brush: &Brush,
    (eye, direction): (DVec3, DVec3),
    (point, distance): (DVec3, f64),
    sockets: &[Socket],
) -> Option<(Brush, DVec3, Socket)> {
    if !brush.magnet || brush.form != Form::Cylinder {
        return None;
    }
    let aimed = |hole: &Socket| {
        let away = point - hole.center;
        let along = away.dot(hole.axis);
        let beside = (away - along * hole.axis).length() - 0.5 * hole.diameter;
        if along.abs() < 0.5 * hole.length + NEAR && beside < NEAR {
            return Some(beside.max(0.0));
        }
        // Le regard passe dans le trou et touche autre chose derrière.
        [-0.5, 0.5].into_iter().find_map(|end| {
            let mouth = hole.center + end * hole.length * hole.axis;
            let slope = direction.dot(hole.axis);
            let reach = (mouth - eye).dot(hole.axis) / slope;
            let miss = (eye + reach * direction - mouth).length();
            let seen = slope.abs() > 1e-6 && (0.0..distance.min(REACH) + 1e-3).contains(&reach);
            (seen && miss < 0.5 * hole.diameter).then_some(0.0)
        })
    };
    let fits = |hole: &&Socket| brush.size.x < hole.diameter + 0.5 * PLAY;
    let (_, hole) = (sockets.iter().filter(fits))
        .filter_map(|hole| Some((aimed(hole)?, *hole)))
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    let mut brush = *brush;
    let wide = brush.size.x.min(hole.diameter - PLAY);
    brush.size = DVec3::new(wide, wide, brush.size.z);
    // L'axe z amené sur celui du trou par une rotation autour de x, puis de y.
    let axis = hole.axis;
    brush.angles = DVec3::new((-axis.y).clamp(-1.0, 1.0).asin(), axis.x.atan2(axis.z), 0.0);
    let along = hole.bottom.map_or(0.0, |bottom| {
        bottom - bottom.signum() * (PLAY + 0.5 * brush.size.z)
    });
    Some((brush, hole.center + along * axis, hole))
}

impl Scene {
    /// Les trous des pièces encore là, dans le monde.
    pub(super) fn sockets(&self) -> Vec<Socket> {
        let placed = |hole: &Hole| {
            let (position, turn) = self.placed(hole.part)?;
            Some(Socket {
                part: hole.part,
                center: position + turn * hole.center,
                axis: turn * hole.axis,
                diameter: hole.diameter,
                length: hole.length,
                bottom: hole.bottom,
            })
        };
        self.drives.holes.iter().filter_map(placed).collect()
    }

    /// Retient l'alésage d'une pièce tournée qu'on pose : un axe s'y centre comme dans un
    /// trou percé. `part` en est un morceau ; la pose est celle de son pinceau.
    pub(super) fn keep_bore(&mut self, part: PartId, brush: &Brush, pose: (DVec3, DQuat)) {
        if brush.form != Form::Custom {
            return;
        }
        let Some(lathe) = brush.outline.lathe().filter(|l| l.bore > 0) else {
            return;
        };
        let Some((at, turn)) = self.placed(part) else {
            return;
        };
        let back = turn.inverse();
        let whole = lathe.size();
        self.drives.holes.push(Hole {
            part,
            center: back * (pose.0 - at),
            axis: back * (pose.1 * DVec3::Z),
            diameter: f64::from(lathe.bore) * 1e-3 * brush.size.x / whole.x,
            length: brush.size.z,
            bottom: None,
        });
    }

    /// Perce, et retient où est le trou s'il est rond.
    pub(super) fn hollow(
        &mut self,
        id: PartId,
        brush: &Brush,
        tool: &[Vec<DVec3>],
        position: DVec3,
        turn: DQuat,
    ) -> Result<Result<(), Refusal>, SimulationError> {
        let whole = self.structures.whole(id);
        let axis = turn * DVec3::Z;
        // Étendue de la pièce le long de l'axe, depuis le milieu de l'outil.
        let span = (whole.iter())
            .filter_map(|part| Some((self.objects.get(part)?, self.placed(*part)?)))
            .flat_map(|(object, (at, turn))| {
                [-axis, axis].map(|way| {
                    let far = object.shape.support(turn.inverse() * way);
                    (at + turn * far.unwrap_or_default() - position).dot(axis)
                })
            })
            .fold((f64::MAX, f64::MIN), |(low, high), x| {
                (low.min(x), high.max(x))
            });
        // Percer remplace les morceaux : ce qui y tenait est repris par les nouveaux.
        let held = |part: &PartId| whole.contains(part);
        let sockets: Vec<Socket> = self
            .sockets()
            .into_iter()
            .filter(|s| held(&s.part))
            .collect();
        let motors: Vec<(DVec3, DVec3)> = (self.drives.motors.iter())
            .filter(|motor| held(&motor.part))
            .filter_map(|motor| {
                let (at, turn) = self.placed(motor.part)?;
                Some((at, turn * motor.axis))
            })
            .collect();
        let made = (self.objects.get(&id)).and_then(|object| {
            let (at, way) = self.placed(id)?;
            let make = object.make.clone()?;
            Some((at + way * make.origin, way * make.turn, make))
        });
        let last = self.objects.keys().last().copied();
        let done = self.bore(id, tool, position, turn)?;
        if done.is_err() {
            return Ok(done);
        }
        if let Some((center, frame, make)) = made {
            let back = frame.inverse();
            let mut holes = make.holes.to_vec();
            holes.push((*brush, back * (position - center), back * turn));
            self.remake(
                last,
                Make {
                    holes: Arc::new(holes),
                    ..make
                },
                (center, frame),
            );
        }
        self.drives.holes.retain(|hole| !held(&hole.part));
        self.drives.motors.retain(|motor| !held(&motor.part));
        let Some(part) = (self.objects.keys().copied()).find(|&part| Some(part) > last) else {
            return Ok(done);
        };
        let Some((at, back)) = self.placed(part).map(|(at, turn)| (at, turn.inverse())) else {
            return Ok(done);
        };
        let mut keep = |socket: Socket| {
            self.drives.holes.push(Hole {
                part,
                center: back * (socket.center - at),
                axis: back * socket.axis,
                diameter: socket.diameter,
                length: socket.length,
                bottom: socket.bottom,
            });
        };
        sockets.into_iter().for_each(&mut keep);
        if brush.form == Form::Cylinder {
            let half = 0.5 * brush.size.z;
            let (low, high) = (span.0.max(-half), span.1.min(half));
            let middle = 0.5 * (low + high);
            // Un bout encore dans la matière ferme le trou ; pas s'il n'y reste qu'une pellicule.
            let closed = [(low, span.0 < -half - PLAY), (high, span.1 > half + PLAY)];
            let bottom = closed
                .into_iter()
                .find(|end| end.1)
                .map(|end| end.0 - middle);
            keep(Socket {
                part,
                center: position + middle * axis,
                axis,
                diameter: brush.size.x,
                length: high - low,
                bottom,
            });
        }
        for (_, axis) in motors {
            self.drives.motors.push(Motor {
                part,
                axis: back * axis,
                push: Push::default(),
            });
        }
        Ok(done)
    }

    /// Les morceaux qu'un perçage a créés après `last` savent refaire leur pièce, dont `frame`
    /// est le repère dans le monde.
    fn remake(&mut self, last: Option<PartId>, make: Make, (center, frame): (DVec3, DQuat)) {
        let of = |object: &Object| object.make.as_ref().map(|make| make.serial);
        let ids: Vec<PartId> = (self.objects.iter())
            .filter(|(id, object)| Some(**id) > last || of(object) == Some(make.serial))
            .map(|(id, _)| *id)
            .collect();
        let volume = ids.iter().map(|id| self.objects[id].volume).sum();
        for id in ids {
            let Some((at, way)) = self.placed(id) else {
                continue;
            };
            if let Some(object) = self.objects.get_mut(&id) {
                object.make = Some(Make {
                    origin: way.inverse() * (center - at),
                    turn: way.inverse() * frame,
                    volume,
                    ..make.clone()
                });
            }
        }
    }

    /// Direction de l'axe d'une pièce, dans son repère : celui de son trou, sinon celui de
    /// sa forme si elle est ronde.
    fn axle(&self, id: PartId) -> Option<DVec3> {
        let whole = self.structures.whole(id);
        let hole = self.sockets().into_iter().find(|s| whole.contains(&s.part));
        if let Some(hole) = hole {
            return Some(self.placed(id)?.1.inverse() * hole.axis);
        }
        let brush = self.objects.get(&id)?.brush?;
        matches!(brush.form, Form::Cylinder | Form::Prism).then_some(DVec3::Z)
    }

    /// Pose un moteur sur la pièce visée, l'inverse, puis le retire.
    pub fn motor(&mut self, eye: DVec3, direction: DVec3) -> &'static str {
        let Some(id) = self.aim(eye, direction).and_then(|aim| aim.part) else {
            return "MOTEUR: VISER UNE PIECE RONDE OU PERCEE";
        };
        let message = self.drive(id);
        if let Some(rank) = self.rank(Support::Part(id)) {
            self.note(crate::storage::Op::Motor(rank));
        }
        message
    }

    /// Voir [`Self::motor`].
    pub(super) fn drive(&mut self, id: PartId) -> &'static str {
        // Sur une puce, la même touche change de programme.
        if let Some(message) = self.next_program(id) {
            return message;
        }
        let whole = self.structures.whole(id);
        if let Some(rank) = (self.drives.motors.iter()).position(|m| whole.contains(&m.part)) {
            let motor = &mut self.drives.motors[rank];
            // Du premier sens à l'autre, puis plus de moteur.
            if first_way(motor.axis) {
                motor.axis = -motor.axis;
                return "MOTEUR INVERSE   (U ENCORE: LE RETIRER)";
            }
            self.drives.motors.remove(rank);
            return "MOTEUR RETIRE";
        }
        if self.structures.anchored(id) {
            return "MOTEUR: CETTE PIECE EST SCELLEE, ELLE NE PEUT PAS TOURNER";
        }
        let Some(axis) = self.axle(id) else {
            return "MOTEUR: VISER UNE PIECE RONDE OU PERCEE";
        };
        self.drives.motors.push(Motor {
            part: id,
            axis: if first_way(axis) { axis } else { -axis },
            push: Push::default(),
        });
        "MOTEUR POSE: 400 N.M, 38 TR/MIN   (U ENCORE: L INVERSER)"
    }

    /// Vitesse de rotation (rad/s) d'une pièce autour d'un axe du monde.
    pub(super) fn spin(&self, id: PartId, axis: DVec3) -> f64 {
        let body = self.structures.body(id);
        body.and_then(|body| self.simulation.rotation(body))
            .map_or(0.0, |rotation| rotation.angular_velocity.dot(axis))
    }

    /// Vitesse de rotation (rad/s) d'une pièce, quel qu'en soit l'axe.
    fn whirl(&self, id: PartId) -> f64 {
        let body = self.structures.body(id);
        body.and_then(|body| self.simulation.rotation(body))
            .map_or(0.0, |rotation| rotation.angular_velocity.length())
    }

    /// Fait tourner une pièce autour de `axis` (monde), jusqu'à [`SPEED`], sans à-coup
    /// depuis le dernier couple.
    fn turn(&mut self, id: PartId, axis: DVec3, last: Push) -> Push {
        /// Bras des deux forces opposées, en m.
        const ARM: f64 = 0.05;
        /// Temps (s) pour atteindre le couple au plus.
        const RISE: f64 = 1.0;
        let Some((at, _)) = self.placed(id).filter(|_| !self.structures.anchored(id)) else {
            return Push::default();
        };
        // Moment d'inertie du groupe, à peu près : de quoi ne pas dépasser la vitesse.
        let parts = self.structures.group(id).into_iter();
        let inertia: f64 = parts
            .filter_map(|part| {
                let (object, (place, turn)) = (self.objects.get(&part)?, self.placed(part)?);
                let (low, high) = bounds(object.shape.as_ref(), place, turn);
                let away = (place - at).reject_from_normalized(axis);
                let size = (high - low).reject_from_normalized(axis);
                Some(object.mass * (away.length_squared() + size.length_squared() / 16.0))
            })
            .sum();
        let missing = SPEED - self.spin(id, axis);
        // Couple qui rattraperait toute la vitesse manquante en un pas.
        let all = inertia * missing / TIME_STEP;
        let held = (last.held + 0.02 * all).clamp(0.0, TORQUE);
        let torque = (0.5 * all + held).clamp(0.0, TORQUE);
        let torque = torque.min(last.torque + TORQUE * TIME_STEP / RISE);
        let side = axis.any_orthonormal_vector();
        let force = axis.cross(side) * (0.5 * torque / ARM);
        self.structures.press(id, at + ARM * side, force);
        self.structures.press(id, at - ARM * side, -force);
        Push { torque, held }
    }

    /// Les moteurs poussent, le brûleur chauffe.
    pub(super) fn spin_up(&mut self) {
        self.drives.steps += 1;
        let present = |part: &PartId| self.objects.contains_key(part);
        self.drives.motors.retain(|motor| present(&motor.part));
        self.drives.holes.retain(|hole| present(&hole.part));
        for rank in 0..self.drives.motors.len() {
            let Motor { part, axis, push } = self.drives.motors[rank];
            let axis = self.placed(part).map_or(axis, |(_, turn)| turn * axis);
            self.drives.motors[rank].push = self.turn(part, axis, push);
        }
        (self.drives.engines).retain(|engine| self.objects.contains_key(&engine.shaft));
        for rank in 0..self.drives.engines.len() {
            let mut engine = self.drives.engines[rank];
            let axis = self.placed(engine.shaft).zip(self.axle(engine.shaft));
            let axis = axis.map_or(DVec3::Y, |((_, turn), axis)| turn * axis);
            if engine.burner
                && self.spin(engine.shaft, axis).abs() < GOVERNED
                && self.drives.steps.is_multiple_of(BURN)
                && self.objects.contains_key(&engine.floor)
            {
                // Percé, le fond est en plusieurs morceaux.
                for part in self.pieces(engine.floor) {
                    self.heat(part, None);
                }
            }
            match engine.starter {
                None if self.has_steam(&engine) => {
                    engine.starter = Some(START);
                }
                Some(left @ 1..) => {
                    let full = Push {
                        torque: TORQUE,
                        held: 0.0,
                    };
                    self.turn(engine.shaft, axis, full);
                    engine.starter = Some(left - 1);
                }
                _ => {}
            }
            self.drives.engines[rank] = engine;
        }
    }

    /// Les morceaux de la pièce posée dont vient `id`, qu'un trou a pu découper.
    fn pieces(&self, id: PartId) -> Vec<PartId> {
        let serial = |object: &Object| object.make.as_ref().map(|make| make.serial);
        let Some(own) = self.objects.get(&id).and_then(serial) else {
            return vec![id];
        };
        (self.objects.iter())
            .filter(|(_, object)| serial(object) == Some(own))
            .map(|(id, _)| *id)
            .collect()
    }

    /// Met un brûleur sous `floor` et un démarreur sur `shaft`.
    pub(super) fn install(&mut self, floor: PartId, shaft: PartId) {
        self.drives.engines.push(Engine {
            floor,
            shaft,
            burner: true,
            starter: None,
        });
    }

    /// Fond et arbre de chaque machine.
    pub(super) fn engines(&self) -> impl Iterator<Item = [PartId; 2]> {
        self.drives.engines.iter().map(|e| [e.floor, e.shaft])
    }

    /// Vrai quand toutes les machines tournent sans leur démarreur.
    #[cfg(test)]
    pub(super) fn launched(&self) -> bool {
        (self.drives.engines.iter()).all(|engine| engine.starter == Some(0))
    }

    /// Pièces motorisées, et si leur moteur a été inversé.
    pub(super) fn motors(&self) -> impl Iterator<Item = (PartId, bool)> {
        (self.drives.motors.iter()).map(|motor| (motor.part, !first_way(motor.axis)))
    }

    /// Température (°C) et surpression (Pa) de la chaudière d'une machine, et sa fuite (m²).
    fn boiler(&self, engine: &Engine) -> Option<[f64; 3]> {
        let [temperature, over, leak] = self.chambers.heated(&self.pieces(engine.floor))?;
        Some([temperature - 273.15, over, leak])
    }

    /// Vrai si l'eau bout, et si une chaudière fermée a la pression de quelques tours.
    fn has_steam(&self, engine: &Engine) -> bool {
        /// Fuite d'une chaudière ouverte : la lumière d'un cylindre.
        const OPEN: f64 = 1e-3;
        self.boiler(engine)
            .is_some_and(|[celsius, over, leak]| celsius > 99.0 && (leak > OPEN || over > READY))
    }

    /// Allume ou coupe le brûleur des machines à vapeur.
    pub(super) fn stoke(&mut self, more: i32) {
        if more != 0 {
            for engine in &mut self.drives.engines {
                engine.burner = more > 0;
            }
        }
    }

    /// Lignes de l'affichage.
    pub(super) fn drive_lines(&self) -> Vec<String> {
        const LISTED: usize = 3;
        let mut lines = Vec::new();
        for engine in self.drives.engines.iter().take(LISTED) {
            let turning = rpm(self.whirl(engine.shaft));
            lines.push(match engine.starter {
                None => format!(
                    "L EAU CHAUFFE: {:.0} C   LE DEMARREUR ATTEND LA VAPEUR",
                    self.boiler(engine).map_or(0.0, |[celsius, ..]| celsius)
                ),
                Some(1..) => format!("LE DEMARREUR LANCE LE VOLANT: {turning:.0} TR/MIN"),
                Some(0) => format!("LA VAPEUR SEULE FAIT TOURNER LE VOLANT: {turning:.0} TR/MIN"),
            });
            lines.push(format!(
                "BRULEUR {}   (FLECHES HAUT ET BAS; REGLE A {:.0} TR/MIN)",
                if engine.burner { "ALLUME" } else { "COUPE" },
                rpm(GOVERNED)
            ));
        }
        for motor in self.drives.motors.iter().take(LISTED) {
            let axis = self
                .placed(motor.part)
                .map_or(motor.axis, |(_, turn)| turn * motor.axis);
            lines.push(format!(
                "MOTEUR: {:.0} TR/MIN   COUPLE {:.0} N.M",
                rpm(self.spin(motor.part, axis)),
                motor.push.torque
            ));
        }
        lines
    }
}

/// Vrai pour le premier sens de rotation proposé : la plus grande composante positive.
fn first_way(axis: DVec3) -> bool {
    let size = axis.abs();
    let most = (0..3).max_by(|&a, &b| size[a].total_cmp(&size[b]));
    axis[most.unwrap_or(2)] > 0.0
}

#[cfg(test)]
mod tests {
    use physics_structures::{Fixing, MATERIALS};

    use super::*;
    use crate::objects;
    use crate::scene::{Kind, tests::look_at};

    fn at(scene: &Scene, id: PartId) -> DVec3 {
        scene.placed(id).unwrap().0
    }

    fn clear(scene: &mut Scene) {
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        for id in ids {
            scene.remove_part(id).unwrap();
        }
    }

    /// Avance d'un pas ; rien ne doit casser.
    fn step(scene: &mut Scene) {
        scene.step().unwrap();
        assert_eq!(scene.take_broken(), None);
    }

    #[test]
    fn mechanisms_move_as_their_geometry_says() {
        let mut scene = Scene::new(Kind::Mechanisms).unwrap();
        clear(&mut scene);
        let mut put = |(gadget, wanted): (objects::Gadget, [usize; 2]), x: f64| {
            let parts = scene.furnish(&gadget, DVec3::X * x).unwrap();
            wanted.map(|rank| parts[rank])
        };
        let [small, big] = put(objects::gears(), -1.9);
        let [beam, load] = put(objects::lever(), -0.5);
        let [cam, push] = put(objects::cam(), 0.7);
        let start = (at(&scene, push).z, at(&scene, load).z);
        let (mut turned, mut other, mut round) = (0.0, 0.0, 0.0_f64);
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        for k in 0..720 {
            step(&mut scene);
            turned += scene.spin(small, DVec3::Y) * TIME_STEP;
            other += scene.spin(big, DVec3::Y) * TIME_STEP;
            round += scene.spin(cam, DVec3::Y) * TIME_STEP;
            // Le premier tour finit de poser les pièces.
            if k > 240 {
                let height = at(&scene, push).z - start.0;
                (low, high) = (low.min(height), high.max(height));
            }
        }
        let lifted = at(&scene, load).z - start.1;
        let lean = scene.placed(beam).unwrap().1 * DVec3::X;
        println!(
            "roues {turned:.2} {other:.2} rad, came {round:.1} rad, course {:.4} m, charge levée de {lifted:.4} m, levier {:.3}",
            high - low,
            -lean.z
        );
        // 12 dents pour 24 : moitié moins vite, en sens inverse. Au plus une dent de jeu.
        assert!(turned.abs() > 15.0, "{turned}");
        assert!((other / turned + 0.5).abs() < 0.01, "{}", other / turned);
        // Le poussoir monte et descend du double de l'écart de la came.
        assert!(round.abs() > 2.0 * TAU, "{round}");
        assert!((high - low - 0.12).abs() < 0.005, "{low} {high}");
        // 13,5 kg en soulèvent 53,8, à bras inégaux.
        assert!((0.02..0.04).contains(&lifted), "{lifted}");
    }

    #[test]
    #[ignore = "long : trente-cinq secondes de calcul"]
    fn the_engine_runs_on_its_own_steam() {
        let mut scene = Scene::new(Kind::Engine).unwrap();
        let shaft = scene.drives.engines[0].shaft;
        let mut alone = 0;
        let mut turns = 0.0;
        for _ in 0..120 * 50 {
            step(&mut scene);
            if scene.drives.engines[0].starter == Some(0) {
                alone += 1;
                // Le démarreur l'a lancée à 4 rad/s : seule la vapeur va plus vite.
                turns += scene.spin(shaft, DVec3::Y) * TIME_STEP / TAU;
            }
        }
        // Le sens dépend du bout d'arbre lancé.
        let speed = scene.spin(shaft, DVec3::Y).abs();
        let turns = turns.abs();
        println!(
            "{turns:.1} tours en {:.0} s sans démarreur, {speed:.2} rad/s",
            f64::from(alone) * TIME_STEP
        );
        assert!(alone > 1200 && turns > 9.0, "{alone} {turns}");
        assert!(speed > 1.3 * SPEED && speed < 1.3 * GOVERNED, "{speed}");
    }

    /// Deux joues ancrées percées d'un même trou, et un axe posé dedans comme le ferait le
    /// joueur, en visant le trou.
    fn pivot(name: &str) -> (Scene, PartId) {
        let mut scene = Scene::new(Kind::Mechanisms).unwrap();
        clear(&mut scene);
        let post = Brush {
            size: DVec3::new(0.4, 0.3, 1.0),
            snap: false,
            ..Brush::default()
        };
        let model = post.model().unwrap();
        let mut post = scene.pending(post, model, DVec3::Z * 0.5);
        post.prefer(Fixing::Anchor);
        scene.confirm(post).unwrap();
        let drill = Brush {
            form: Form::Cylinder,
            size: DVec3::new(0.1, 0.1, 0.4),
            snap: false,
            ..Brush::default()
        };
        let (eye, direction) = look_at(DVec3::new(0.0, -0.15, 0.7));
        scene.drill(&drill, eye, direction).unwrap().unwrap();
        let axle = Brush {
            size: DVec3::new(0.1, 0.1, 0.6),
            material: MATERIALS.iter().find(|m| m.name == name).unwrap(),
            magnet: true,
            ..drill
        };
        // Visé un peu à côté du centre.
        let (eye, direction) = look_at(DVec3::new(0.02, -0.15, 0.71));
        let mut pending = scene.prepare(&axle, eye, direction).unwrap().unwrap();
        pending.prefer(Fixing::Bolts);
        scene.confirm(pending).unwrap();
        let id = *scene.objects.keys().last().unwrap();
        (scene, id)
    }

    #[test]
    fn an_axle_aimed_at_a_hole_centres_and_turns_in_it() {
        let (mut scene, axle) = pivot("BRONZE HUILE");
        let place = at(&scene, axle);
        assert!(
            (place - DVec3::new(0.0, 0.0, 0.7)).length() < 3e-3,
            "{place}"
        );
        let brush = scene.objects[&axle].brush.unwrap();
        assert!((brush.size.x - 0.099).abs() < 1e-9);
        assert!(!scene.structures.anchored(axle), "fixé à son trou");
        // Un moteur le fait tourner ; retiré, le frottement l'arrête.
        assert!(scene.drive(axle).starts_with("MOTEUR POSE"));
        for _ in 0..240 {
            step(&mut scene);
        }
        let axis = scene.placed(axle).unwrap().1 * DVec3::Z;
        let speed = scene.spin(axle, axis).abs();
        assert!((speed - SPEED).abs() < 0.1 * SPEED, "{speed}");
        assert!(scene.drive(axle).starts_with("MOTEUR INVERSE"));
        assert_eq!(scene.drive(axle), "MOTEUR RETIRE");
        for _ in 0..240 {
            step(&mut scene);
        }
        let speed = scene.spin(axle, axis).abs();
        assert!(speed < 0.05, "{speed}");
        assert!((at(&scene, axle) - place).length() < 3e-3);
    }

    #[test]
    fn holes_and_motors_survive_a_second_hole_and_a_file() {
        let (mut scene, axle) = pivot("PTFE");
        assert_eq!(scene.sockets().len(), 1);
        let (eye, direction) = look_at(DVec3::new(0.0, -0.15, 0.3));
        let brush = Brush {
            form: Form::Cylinder,
            size: DVec3::new(0.08, 0.08, 0.1),
            snap: false,
            ..Brush::default()
        };
        scene.drill(&brush, eye, direction).unwrap().unwrap();
        let sockets = scene.sockets();
        assert_eq!(sockets.len(), 2);
        // Le premier traverse les 30 cm ; le second est borgne.
        let (through, blind) = (sockets[0], sockets[1]);
        assert!(through.bottom.is_none() && (through.length - 0.3).abs() < 3e-3);
        assert!(blind.bottom.is_some() && (blind.length - 0.1).abs() < 3e-3);
        let (_, center, _) = seat(
            &Brush {
                magnet: true,
                size: DVec3::new(0.08, 0.08, 0.2),
                ..brush
            },
            (eye, direction),
            (DVec3::new(0.0, -0.15, 0.3), 2.0),
            &sockets,
        )
        .unwrap();
        // 10 cm dedans, 10 cm dehors.
        assert!(
            (center - DVec3::new(0.0, -0.15, 0.3)).length() < 5e-3,
            "{center}"
        );
        let rank = scene.rank(Support::Part(axle)).unwrap();
        scene.drive(axle);
        scene.note(crate::storage::Op::Motor(rank));
        let text = scene.scenario(crate::settings::Precision::default()).text();
        assert!(text.contains(&format!("moteur\t{rank}\n")), "{text}");
        crate::storage::Scenario::parse(&text).unwrap();
    }
}
