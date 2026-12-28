//! L'aimant de la pose : une pièce visée près d'une autre vient se coller contre
//! elle, puis s'aligne sur ses bords.

use engine_core::{DQuat, DVec3, Shape, shape_gap};

use super::bounds;
use crate::build::{Brush, Model};
use crate::ray::Hitbox;

/// Distance d'attraction, en mètres : la largeur de la pièce, entre ces bornes.
const PULL: (f64, f64) = (0.05, 0.15);
/// Jeu laissé entre deux pièces, comme contre la surface visée.
const GAP: f64 = 1e-3;
/// Écart sous lequel deux pièces se touchent, et recouvrement toléré.
const TOUCHING: f64 = 3e-3;
const OVERLAP: f64 = -2e-3;
/// Longueur commune sous laquelle deux faces ne font que se frôler.
const SHARED: f64 = 5e-3;
/// Sinus sous lequel deux directions passent pour perpendiculaires : une pièce au
/// repos penche toujours un peu.
const SQUARE: f64 = 0.02;

/// Pièce déjà là.
pub struct Neighbour<'a> {
    pub shape: &'a dyn Shape,
    pub hitbox: &'a Hitbox,
    pub position: DVec3,
    pub orientation: DQuat,
}

/// Étendue d'une forme placée le long d'un axe unitaire.
fn span(shape: &dyn Shape, position: DVec3, orientation: DQuat, axis: DVec3) -> (f64, f64) {
    let reach = |axis: DVec3| {
        let local = orientation.inverse() * axis;
        let point = shape.support(local);
        point.map_or(0.0, |p| p.dot(local) + shape.rounding())
    };
    let middle = position.dot(axis);
    (middle - reach(-axis), middle + reach(axis))
}

/// Normales des faces d'une pièce placée ; aucune pour une sphère.
fn faces(hitbox: &Hitbox, orientation: DQuat) -> impl Iterator<Item = DVec3> {
    let planes = match hitbox {
        Hitbox::Sphere(_) => &[][..],
        Hitbox::Convex(planes) => planes,
    };
    planes.iter().map(move |&(normal, _)| orientation * normal)
}

/// Voisine à portée, et ce qui se relit souvent.
struct Near<'a> {
    piece: Neighbour<'a>,
    bounds: (DVec3, DVec3),
    /// Hauteur dont elle dépasse du dessous de la pièce, selon la surface visée.
    top: f64,
}

impl Near<'_> {
    fn span(&self, axis: DVec3) -> (f64, f64) {
        let piece = &self.piece;
        span(piece.shape, piece.position, piece.orientation, axis)
    }
}

struct Magnet<'a> {
    model: &'a Model,
    turn: DQuat,
    /// Normale de la surface visée : la pièce ne fait que glisser dessus.
    normal: DVec3,
    near: Vec<Near<'a>>,
    /// Directions déjà réglées.
    locked: Vec<DVec3>,
}

impl Magnet<'_> {
    fn span(&self, at: DVec3, axis: DVec3) -> (f64, f64) {
        span(self.model.shape.as_ref(), at, self.turn, axis)
    }

    /// Écart avec une voisine, morceau par morceau : négatif s'ils se recouvrent.
    fn gap(&self, at: DVec3, other: &Near<'_>) -> f64 {
        let (low, high) = bounds(self.model.shape.as_ref(), at, self.turn);
        let margin = DVec3::splat(2.0 * TOUCHING);
        let (min, max) = other.bounds;
        if !((low - margin).cmplt(max).all() && min.cmplt(high + margin).all()) {
            return f64::INFINITY;
        }
        let theirs = (
            other.piece.shape,
            other.piece.position,
            other.piece.orientation,
        );
        let gaps = self.model.parts.iter().filter_map(|part| {
            let center = at + self.turn * part.center;
            Some(shape_gap((part.shape.as_ref(), center, self.turn), theirs)?.0)
        });
        gaps.fold(f64::INFINITY, f64::min)
    }

    /// Voisines qui dépassent de la surface visée : les seules qu'une pièce
    /// glissant dessus peut heurter.
    fn beside(&self) -> impl Iterator<Item = &Near<'_>> {
        self.near.iter().filter(|other| other.top > SHARED)
    }

    fn is_free(&self, at: DVec3) -> bool {
        self.beside().all(|other| self.gap(at, other) >= OVERLAP)
            && self.span(at, DVec3::Z).0 >= OVERLAP
    }

    /// Direction de glissement vers une face de normale `face`, si elle est encore
    /// libre.
    fn slide(&self, face: DVec3) -> Option<DVec3> {
        let mut fixed = self.locked.iter().chain([&self.normal]);
        fixed
            .all(|axis| axis.dot(face).abs() < SQUARE)
            .then(|| face.reject_from_normalized(self.normal).normalize())
    }

    fn pull(&self, at: DVec3, axis: DVec3) -> f64 {
        let (low, high) = self.span(at, axis);
        (high - low).clamp(PULL.0, PULL.1)
    }

    /// Plus petit glissement qui colle la pièce contre une voisine ou le sol. Une
    /// pièce qui déborde dans l'obstacle est repoussée, même de loin.
    fn contact(&self, at: DVec3) -> Option<(DVec3, f64)> {
        let mut offers = Vec::new();
        if let Some(axis) = self.slide(DVec3::Z) {
            let shift = (GAP - self.span(at, DVec3::Z).0) / axis.z;
            if shift >= -self.pull(at, axis) {
                offers.push((axis, shift, None));
            }
        }
        for other in self.beside() {
            for face in faces(other.piece.hitbox, other.piece.orientation) {
                let Some(axis) = self.slide(face) else {
                    continue;
                };
                let edge = other.span(face).1;
                let shift = (edge + GAP - self.span(at, face).0) / axis.dot(face);
                let pushed = || shift > 0.0 && at.dot(face) > edge && self.gap(at, other) < OVERLAP;
                if shift.abs() <= self.pull(at, axis) || pushed() {
                    offers.push((axis, shift, Some(other)));
                }
            }
        }
        nearest(offers, |axis, shift, other| {
            let Some(other) = other else {
                return true;
            };
            let there = at + axis * shift;
            // Face contre face, et non arête contre arête.
            let shared = [self.normal, self.normal.cross(axis)].iter().all(|&side| {
                let (mine, theirs) = (self.span(there, side), other.span(side));
                mine.1.min(theirs.1) - mine.0.max(theirs.0) > SHARED
            });
            shared && (OVERLAP..=TOUCHING).contains(&self.gap(there, other))
        })
    }

    /// Plus petit glissement qui met une face de la pièce dans le prolongement
    /// d'une face d'une voisine qu'elle touche.
    fn flush(&self, at: DVec3) -> Option<(DVec3, f64)> {
        let parts = self.model.parts.iter();
        let mine: Vec<DVec3> = parts
            .flat_map(|part| faces(&part.hitbox, self.turn))
            .collect();
        let mut offers = Vec::new();
        for other in &self.near {
            for face in faces(other.piece.hitbox, other.piece.orientation) {
                let Some(axis) = self.slide(face) else {
                    continue;
                };
                let shift = (other.span(face).1 - self.span(at, face).1) / axis.dot(face);
                if shift.abs() <= self.pull(at, axis)
                    && mine.iter().any(|normal| normal.dot(face) > 1.0 - 1e-4)
                {
                    offers.push((axis, shift, other));
                }
            }
        }
        // Le même glissement, proposé par plusieurs voisines, n'est jugé qu'une fois.
        let mut taken: Vec<DVec3> = Vec::new();
        nearest(offers, |axis, shift, other| {
            let slide = axis * shift;
            if taken.iter().any(|t| (*t - slide).length_squared() < 1e-12)
                || self.gap(at, other) > TOUCHING
                || self.gap(at + slide, other) > TOUCHING
            {
                return false;
            }
            let free = self.is_free(at + slide);
            if !free {
                taken.push(slide);
            }
            free
        })
    }
}

/// Le plus petit glissement proposé qui convient. Les petits sont jugés d'abord :
/// juger coûte bien plus que proposer.
fn nearest<T>(
    mut offers: Vec<(DVec3, f64, T)>,
    mut suits: impl FnMut(DVec3, f64, T) -> bool,
) -> Option<(DVec3, f64)> {
    offers.sort_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
    offers
        .into_iter()
        .find_map(|(axis, shift, from)| suits(axis, shift, from).then_some((axis, shift)))
}

/// Centre où poser la forme du pinceau contre la surface visée. L'aimant, si
/// `brush.magnet`, passe avant la grille, qui règle les directions restées libres.
pub fn center<'a>(
    brush: &Brush,
    model: &Model,
    point: DVec3,
    normal: DVec3,
    neighbours: impl Iterator<Item = Neighbour<'a>>,
) -> DVec3 {
    let gridded = brush.center(model.shape.as_ref(), point, normal);
    if !brush.magnet {
        return gridded;
    }
    let free = Brush {
        snap: false,
        ..*brush
    };
    let mut at = free.center(model.shape.as_ref(), point, normal);
    let turn = brush.orientation();
    // Une pièce repoussée glisse d'au plus sa propre étendue.
    let (low, high) = bounds(model.shape.as_ref(), at, turn);
    let margin = DVec3::splat((high - low).length() + PULL.1);
    let base = span(model.shape.as_ref(), at, turn, normal).0;
    let near = neighbours.filter_map(|piece| {
        let (min, max) = bounds(piece.shape, piece.position, piece.orientation);
        let close = (low - margin).cmplt(max).all() && min.cmplt(high + margin).all();
        close.then(|| Near {
            bounds: (min, max),
            top: span(piece.shape, piece.position, piece.orientation, normal).1 - base,
            piece,
        })
    });
    let mut magnet = Magnet {
        model,
        turn,
        normal,
        near: near.collect(),
        locked: Vec::new(),
    };
    // Se coller d'abord, s'aligner ensuite : deux directions en tout.
    for find in [Magnet::contact, Magnet::flush] {
        while magnet.locked.len() < 2
            && let Some((axis, shift)) = find(&magnet, at)
        {
            at += axis * shift;
            magnet.locked.push(axis);
        }
    }
    let rest = (magnet.locked.iter()).fold(gridded - at, |rest, &axis| {
        rest.reject_from_normalized(axis)
    });
    if magnet.locked.is_empty() || magnet.is_free(at + rest) {
        at + rest
    } else {
        at
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::Form;

    fn block(size: [f64; 3]) -> Brush {
        Brush {
            size: DVec3::from_array(size),
            magnet: true,
            ..Brush::default()
        }
    }

    /// Centre choisi pour `brush` visant `point`, parmi ces pièces posées.
    fn aimed(brush: &Brush, point: [f64; 3], normal: DVec3, placed: &[(Brush, DVec3)]) -> DVec3 {
        let models: Vec<Model> = placed.iter().map(|(b, _)| b.model().unwrap()).collect();
        let others = models
            .iter()
            .zip(placed)
            .map(|(model, &(b, position))| Neighbour {
                shape: model.shape.as_ref(),
                hitbox: &model.parts[0].hitbox,
                position,
                orientation: b.orientation(),
            });
        let model = brush.model().unwrap();
        center(brush, &model, DVec3::from_array(point), normal, others)
    }

    fn close(found: DVec3, expected: [f64; 3]) {
        let expected = DVec3::from_array(expected);
        assert!((found - expected).length() < 1e-9, "{found} {expected}");
    }

    #[test]
    fn a_floor_joins_another_that_is_off_the_grid() {
        let floor = block([2.0, 2.0, 0.1]);
        let first = [(floor, DVec3::new(0.037, 0.021, 0.051))];
        // Sol visé un peu trop loin, puis trop près : même place.
        for x in [2.13, 1.3] {
            let found = aimed(&floor, [x, 0.1, 0.0], DVec3::Z, &first);
            close(found, [2.038, 0.021, 0.051]);
        }
        // Tranche visée : posée au sol, bords alignés.
        let found = aimed(&floor, [1.037, -0.1, 0.06], DVec3::X, &first);
        close(found, [2.038, 0.021, 0.051]);
    }

    #[test]
    fn a_wall_goes_to_the_edge_of_the_floor_and_into_the_corner() {
        let floor = (block([4.0, 4.0, 0.1]), DVec3::new(0.037, 0.021, 0.051));
        let wall = block([0.1, 2.0, 2.0]);
        // Au bord du sol, sans mur voisin : l'autre direction suit la grille.
        let found = aimed(&wall, [1.95, 0.32, 0.101], DVec3::Z, &[floor]);
        close(found, [1.987, 0.3, 1.102]);
        // Un mur en travers déjà posé : contre lui, et toujours au bord.
        let across = (block([4.0, 0.1, 2.0]), DVec3::new(0.037, 1.971, 1.102));
        let found = aimed(&wall, [1.95, 1.2, 0.101], DVec3::Z, &[floor, across]);
        close(found, [1.987, 0.92, 1.102]);
    }

    #[test]
    fn a_turned_wall_continues_another_turned_wall() {
        let mut wall = block([2.0, 0.1, 1.0]);
        wall.angles.z = 30.0_f64.to_radians();
        let along = wall.orientation() * DVec3::X;
        let start = DVec3::new(0.013, 0.027, 0.501);
        let point = start + along + DVec3::Z * 0.1;
        let found = aimed(&wall, point.to_array(), along, &[(wall, start)]);
        close(found, (start + along * 2.001).to_array());
    }

    /// `cargo test --release -p sandbox magnet_cost -- --ignored --nocapture`
    #[test]
    #[ignore = "mesure de performance"]
    fn magnet_cost() {
        // Une grande dalle visée au-dessus d'un pavage de 2 500 cubes.
        let cube = block([0.4; 3]);
        let placed: Vec<_> = (0..2500)
            .map(|i| {
                let (x, y) = (f64::from(i % 50), f64::from(i / 50));
                (cube, DVec3::new(x * 0.401, y * 0.401, 0.201))
            })
            .collect();
        let model = cube.model().unwrap();
        let ground = [0.0, 0.0];
        let slab = [10.03, 10.02];
        for (size, [x, y], z) in [
            ([0.4, 0.4, 0.4], slab, 0.401),
            ([20.0, 20.0, 0.1], slab, 0.401),
            ([20.0, 20.0, 0.1], ground, 0.0),
        ] {
            let brush = block(size);
            let whole = brush.model().unwrap();
            let start = std::time::Instant::now();
            let mut rounds = 0;
            while rounds < 100 && start.elapsed().as_secs_f64() < 3.0 {
                let others = placed.iter().map(|&(_, position)| Neighbour {
                    shape: model.shape.as_ref(),
                    hitbox: &model.parts[0].hitbox,
                    position,
                    orientation: DQuat::IDENTITY,
                });
                center(&brush, &whole, DVec3::new(x, y, z), DVec3::Z, others);
                rounds += 1;
            }
            let millis = 1e3 * start.elapsed().as_secs_f64() / f64::from(rounds);
            println!("{size:?} en {x} {y} {z} : {millis:.3} ms");
        }
    }

    #[test]
    fn far_from_everything_or_switched_off_nothing_pulls() {
        let cube = block([0.4; 3]);
        let first = [(cube, DVec3::new(0.037, 0.021, 0.201))];
        let found = aimed(&cube, [1.23, 0.04, 0.0], DVec3::Z, &first);
        close(found, [1.2, 0.0, 0.201]);
        // Sans grille, l'aimant agit encore ; sans aimant, la grille aussi.
        let point = [0.46, 0.04, 0.0];
        for (snap, magnet, expected) in [
            (true, true, [0.438, 0.021, 0.201]),
            (false, true, [0.438, 0.021, 0.201]),
            (true, false, [0.5, 0.0, 0.201]),
            (false, false, [0.46, 0.04, 0.201]),
        ] {
            let brush = Brush {
                snap,
                magnet,
                ..cube
            };
            close(aimed(&brush, point, DVec3::Z, &first), expected);
        }
        // Une boule se colle aussi, sans arête à aligner.
        let ball = Brush {
            form: Form::Sphere,
            ..cube
        };
        let found = aimed(&ball, [0.5, 0.04, 0.0], DVec3::Z, &first);
        close(found, [0.438, 0.0, 0.201]);
    }
}
