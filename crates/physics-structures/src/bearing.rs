//! Pièce serrée entre deux appuis à plat.
//!
//! Le solveur de contacts ne garde que quelques points d'appui, différents sur
//! deux faces opposées. Pris au mot, ils font fléchir et tordre une pièce qui
//! touche ses voisines partout. Voir « Pièce serrée entre deux faces » dans
//! `.agents/knowledge/physics/mechanics/structures.md`.

use engine_core::DVec3;

use crate::Effort;
use crate::fracture::Cut;

/// Écart d'inclinaison (sinus) sous lequel deux faces se touchent à plat : la
/// tolérance du solveur de contacts pour reconnaître une face.
const FLAT: f64 = 0.02;
/// Part de la face que les appuis couvrent ensemble, près de la coupe.
const COVERED: f64 = 0.7;
/// Points par côté de la grille qui mesure la part couverte d'une face.
const GRID: u32 = 16;
/// Poussée de côté retenue par le frottement des faces, en part de celle qui serre.
const FRICTION: f64 = 0.5;

/// Axes de la pièce : à chacun, ses deux faces d'extrémité.
const AXES: [DVec3; 3] = [DVec3::X, DVec3::Y, DVec3::Z];

/// Rectangle d'appui à plat sur une face d'extrémité, dans le repère de la pièce.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Bearing {
    axis: usize,
    /// Poussée vers les `axis` croissants : l'appui est sur la face basse.
    rising: bool,
    /// Boîte sans épaisseur le long de `axis`.
    low: DVec3,
    high: DVec3,
}

/// Axe de la pièce le long duquel pousse `force`, et son sens.
pub(crate) fn pushed(force: DVec3) -> (usize, bool) {
    let axis = (0..3)
        .max_by(|&a, &b| force[a].abs().total_cmp(&force[b].abs()))
        .unwrap_or(2);
    (axis, force[axis] > 0.0)
}

/// Direction, vers l'extérieur, de la face que pousse une force de cet axe.
pub(crate) fn outward(axis: usize, rising: bool) -> DVec3 {
    if rising { -AXES[axis] } else { AXES[axis] }
}

/// Boîte des sommets d'une face perpendiculaire à `axis` ; `None` si ce n'est pas
/// une face, ou si elle est de travers.
fn flat(points: &[DVec3], axis: usize) -> Option<(DVec3, DVec3)> {
    if points.len() < 3 {
        return None;
    }
    let low = points.iter().copied().fold(DVec3::INFINITY, DVec3::min);
    let high = points.iter().copied().fold(DVec3::NEG_INFINITY, DVec3::max);
    let size = high - low;
    (size[axis] <= FLAT * size.length()).then_some((low, high))
}

impl Bearing {
    /// Appui de la face `own` sur la face `other` d'une voisine ; `None` pour
    /// `other` : un sol rigide, qui dépasse la pièce de partout.
    pub(crate) fn new(
        (axis, rising): (usize, bool),
        own: &[DVec3],
        other: Option<&[DVec3]>,
    ) -> Option<Self> {
        let (mut low, mut high) = flat(own, axis)?;
        if let Some(other) = other {
            let (from, to) = flat(other, axis)?;
            let height = low[axis];
            (low, high) = (low.max(from), high.min(to));
            (low[axis], high[axis]) = (height, height);
        }
        low.cmple(high).all().then_some(Self {
            axis,
            rising,
            low,
            high,
        })
    }

    fn area(&self) -> f64 {
        let size = self.high - self.low;
        size[(self.axis + 1) % 3] * size[(self.axis + 2) % 3]
    }
}

/// Ce qui peut encore fléchir une section serrée entre deux appuis à plat.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Clamp {
    /// Somme des poussées de côté, en N.
    sideways: f64,
    axis: usize,
    size: DVec3,
}

impl Clamp {
    /// Borne les efforts de la section à ceux que causent les poussées de côté.
    pub(crate) fn limit(&self, cut: &Cut, effort: Effort) -> Effort {
        let axis = self.axis;
        let wide = self.size[(axis + 1) % 3].max(self.size[(axis + 2) % 3]);
        // Une poussée et sa retenue : deux forces, d'où la moitié ; leur bras ne
        // dépasse pas l'épaisseur, ni la largeur autour de l'axe serré.
        let most =
            |about: DVec3| 0.5 * self.sideways * (self.size[axis] + about[axis].abs() * wide);
        let bounded = |moment: f64, about: DVec3| moment.clamp(-most(about), most(about));
        Effort {
            shear: effort.shear.min(self.sideways),
            bending: [
                bounded(effort.bending[0], cut.basis[0]),
                bounded(effort.bending[1], cut.basis[1]),
            ],
            torsion: bounded(effort.torsion, cut.normal),
            ..effort
        }
    }
}

/// Section serrée entre deux appuis à plat : chaque face reçoit l'appui juste en
/// face de la charge, qui la comprime sans la faire fléchir, glisser ni se tordre.
/// `forces` : toutes les forces de contact et de liaison.
pub(crate) fn clamped(
    cut: &Cut,
    vertices: &[DVec3],
    bearings: &[Bearing],
    forces: &[DVec3],
) -> Option<Clamp> {
    let low = vertices.iter().copied().fold(DVec3::INFINITY, DVec3::min);
    let high = vertices
        .iter()
        .copied()
        .fold(DVec3::NEG_INFINITY, DVec3::max);
    let axis = (0..3).find(|&axis| {
        [true, false].into_iter().all(|rising| {
            let facing = bearings
                .iter()
                .filter(|b| b.axis == axis && b.rising == rising);
            covers(cut, axis, (low, high), facing)
        })
    })?;
    // Les forces d'une même face s'additionnent d'abord : leur dispersion vient
    // du solveur, seule leur résultante pousse la pièce.
    let (mut squeeze, mut aside, mut faces) = (0.0, 0.0, [DVec3::ZERO; 2]);
    for &force in forces {
        let across = force.reject_from_normalized(AXES[axis]);
        match pushed(force) {
            (found, rising) if found == axis => {
                squeeze += force[axis].abs();
                faces[usize::from(rising)] += across;
            }
            _ => aside += across.length(),
        }
    }
    let size = high - low;
    let width = size[(axis + 1) % 3].min(size[(axis + 2) % 3]);
    let mut rubbing = faces[0].length() + faces[1].length();
    // Tiers central : tant que `T e / N` ne dépasse pas `l / 6`, les appuis,
    // déplacés d'autant, équilibrent les poussées sans aucune traction.
    if aside + rubbing <= squeeze * FRICTION.min(width / (6.0 * size[axis])) {
        return Some(Clamp {
            sideways: 0.0,
            axis,
            size,
        });
    }
    if !crosses(cut, axis) {
        // Coupe en long : les frottements `T` des deux faces se compensent sur
        // place. Leur couple `T e` déplace les appuis en `q = k x`, qui
        // l'équilibre : effort tranchant de `1,5 T e / l` au milieu, sans flexion.
        rubbing *= (1.5 * size[axis] / width).min(1.0);
    }
    Some(Clamp {
        sideways: aside + rubbing,
        axis,
        size,
    })
}

/// Vrai pour une coupe en travers de l'axe serré.
fn crosses(cut: &Cut, axis: usize) -> bool {
    cut.normal[axis].abs() > 0.9
}

/// Vrai si les appuis d'une face tiennent la matière des deux côtés de la coupe.
fn covers<'a>(
    cut: &Cut,
    axis: usize,
    (low, high): (DVec3, DVec3),
    facing: impl Iterator<Item = &'a Bearing>,
) -> bool {
    let size = high - low;
    let others = [(axis + 1) % 3, (axis + 2) % 3];
    if crosses(cut, axis) {
        // En travers de la poussée : toute la face doit porter. Les voisines ne
        // se recouvrent pas, leurs aires s'ajoutent.
        let area: f64 = facing.map(Bearing::area).sum();
        return area >= COVERED * size[others[0]] * size[others[1]];
    }
    // En long : part couverte sur l'épaisseur de part et d'autre. Les appuis
    // comptent ensemble : des gravats tiennent une plaque en mosaïque.
    let facing: Vec<&Bearing> = facing.collect();
    let middle = |rank: u32| (f64::from(rank) + 0.5) / f64::from(GRID);
    let (mut near, mut held) = (0_u32, 0_u32);
    for (i, j) in (0..GRID).flat_map(|i| (0..GRID).map(move |j| (i, j))) {
        let mut point = 0.5 * (low + high);
        point[others[0]] = low[others[0]] + middle(i) * size[others[0]];
        point[others[1]] = low[others[1]] + middle(j) * size[others[1]];
        if (point.dot(cut.normal) - cut.at).abs() > size[axis] {
            continue;
        }
        near += 1;
        held += u32::from(facing.iter().any(|b| {
            others
                .iter()
                .all(|&o| b.low[o] <= point[o] && point[o] <= b.high[o])
        }));
    }
    near > 0 && f64::from(held) >= COVERED * f64::from(near)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Detail;
    use crate::fracture::cuts;

    /// Dalle de 2 × 1 × 0,2 m.
    const HALF: DVec3 = DVec3::new(1.0, 0.5, 0.1);

    fn corners(center: DVec3, half: DVec3) -> Vec<DVec3> {
        (0..8)
            .map(|i| {
                let sign = |bit: u8| if i & bit == 0 { -1.0 } else { 1.0 };
                center + half * DVec3::new(sign(1), sign(2), sign(4))
            })
            .collect()
    }

    /// Face d'une boîte du côté `z` = `height`.
    fn side(center: DVec3, half: DVec3, height: f64) -> Vec<DVec3> {
        let mut points = corners(center, half);
        points.retain(|p| (p.z - height).abs() < 1e-9);
        points
    }

    /// Appui d'un bloc `x` large de `2 half` sur la face haute ou basse.
    fn block(rising: bool, x: f64, half: f64) -> Bearing {
        let height = if rising { -HALF.z } else { HALF.z };
        let other = side(
            DVec3::new(x, 0.0, 2.0 * height),
            DVec3::new(half, 0.5, 0.1),
            height,
        );
        Bearing::new((2, rising), &side(DVec3::ZERO, HALF, height), Some(&other)).unwrap()
    }

    fn is_clamped(normal: DVec3, bearings: &[Bearing]) -> bool {
        let vertices = corners(DVec3::ZERO, HALF);
        let all = Detail {
            thinnest: 0.02,
            ..Detail::STANDARD
        };
        let cut = cuts(&vertices, all, &[])
            .into_iter()
            .find(|cut| cut.normal == normal && cut.at.abs() < 1e-9)
            .unwrap();
        clamped(&cut, &vertices, bearings, &[DVec3::Z, DVec3::NEG_Z]).is_some()
    }

    #[test]
    fn a_plate_between_two_full_faces_is_clamped() {
        let both = [block(true, 0.0, 1.0), block(false, 0.0, 1.0)];
        for normal in AXES {
            assert!(is_clamped(normal, &both), "{normal}");
            assert!(!is_clamped(normal, &both[..1]), "{normal}");
        }
    }

    #[test]
    fn a_tall_wall_pushed_sideways_bends_even_when_clamped() {
        // Mur de 0,2 m d'épaisseur et 3 m de haut, serré en haut et en bas.
        let half = DVec3::new(0.1, 1.0, 1.5);
        let vertices = corners(DVec3::ZERO, half);
        let bearing = |rising: bool| {
            let own = side(DVec3::ZERO, half, if rising { -half.z } else { half.z });
            Bearing::new((2, rising), &own, Some(&own)).unwrap()
        };
        let both = [bearing(true), bearing(false)];
        let cut = cuts(&vertices, Detail::STANDARD, &[])
            .into_iter()
            .find(|cut| cut.normal == DVec3::Z && cut.at.abs() < 1e-9)
            .unwrap();
        let bend = |sideways: f64, moment: f64| {
            // Poussée au milieu, retenue par le frottement des deux faces.
            let hold = DVec3::X * -0.5 * sideways;
            let forces = [DVec3::Z + hold, DVec3::NEG_Z + hold, DVec3::X * sideways];
            let clamp = clamped(&cut, &vertices, &both, &forces).unwrap();
            let effort = Effort {
                normal: -1.0,
                shear: 0.0,
                bending: [moment; 2],
                torsion: 0.0,
                force: DVec3::ZERO,
                moment: DVec3::ZERO,
            };
            clamp.limit(&cut, effort).bending[0]
        };
        // Sans poussée, la flexion est un artefact des points d'appui.
        assert_eq!(bend(0.0, 5.0), 0.0);
        // Dans le tiers central (`T e / N < l / 6`), les appuis l'équilibrent.
        assert_eq!(bend(0.01, 5.0), 0.0);
        // Poutre poussée au milieu, `M = T h / 4` au plus (`T h / 8` encastrée) :
        // la borne la laisse entière.
        for push in [0.1, 1.0, 100.0] {
            let moment = push * 3.0 / 4.0;
            assert_eq!(bend(push, moment), moment);
        }
    }

    #[test]
    fn a_slab_across_a_gap_is_not_clamped() {
        // Deux murs sous les bouts, chargée partout : le milieu est dans le vide.
        let spanning = [
            block(true, -0.8, 0.2),
            block(true, 0.8, 0.2),
            block(false, 0.0, 1.0),
        ];
        assert!(!is_clamped(DVec3::X, &spanning));
        assert!(!is_clamped(DVec3::Z, &spanning));
        // Deux blocs jointifs portent comme un seul.
        let joined = [
            block(true, -0.5, 0.5),
            block(true, 0.5, 0.5),
            block(false, 0.0, 1.0),
        ];
        assert!(is_clamped(DVec3::X, &joined));
        // Charge concentrée au milieu, sol partout : pas serrée au-delà.
        let narrow = [block(true, 0.0, 1.0), block(false, 0.0, 0.1)];
        assert!(!is_clamped(DVec3::X, &narrow));
    }

    #[test]
    fn a_mosaic_of_rubble_holds_a_plate_like_one_block() {
        // Pavés de 0,25 × 0,25 m, chacun trop petit pour porter seul.
        let mosaic = |rising: bool, kept: &dyn Fn(f64) -> bool| -> Vec<Bearing> {
            let height = if rising { -HALF.z } else { HALF.z };
            let own = side(DVec3::ZERO, HALF, height);
            (0..8)
                .flat_map(|i| (0..4).map(move |j| (f64::from(i), f64::from(j))))
                .map(|(i, j)| DVec3::new(0.25 * i - 0.875, 0.25 * j - 0.375, 2.0 * height))
                .filter(|center| kept(center.x))
                .map(|center| {
                    let stone = side(center, DVec3::new(0.12, 0.12, 0.1), height);
                    Bearing::new((2, rising), &own, Some(&stone)).unwrap()
                })
                .collect()
        };
        let all = [mosaic(true, &|_| true), mosaic(false, &|_| true)].concat();
        for normal in AXES {
            assert!(is_clamped(normal, &all), "{normal}");
        }
        // Sans pavé sous le milieu, la plaque franchit un vide : elle fléchit.
        let gap = [mosaic(true, &|x| x.abs() > 0.3), mosaic(false, &|_| true)].concat();
        assert!(!is_clamped(DVec3::X, &gap));
        // Tenue d'un seul côté non plus.
        assert!(!is_clamped(DVec3::X, &mosaic(true, &|_| true)));
    }

    #[test]
    fn only_a_flat_face_bears() {
        let own = side(DVec3::ZERO, HALF, -HALF.z);
        let tilted = |slope: f64| -> Vec<DVec3> {
            own.iter().map(|p| *p + DVec3::Z * slope * p.x).collect()
        };
        assert!(Bearing::new((2, true), &own, Some(&tilted(0.005))).is_some());
        assert!(Bearing::new((2, true), &own, Some(&tilted(0.05))).is_none());
        // Une arête, un point.
        assert!(Bearing::new((2, true), &own, Some(&own[..2])).is_none());
        // Une voisine qui ne recouvre pas la face.
        let away: Vec<DVec3> = own.iter().map(|p| *p + DVec3::X * 3.0).collect();
        assert!(Bearing::new((2, true), &own, Some(&away)).is_none());
        assert!(Bearing::new((2, true), &own, None).is_some());
    }
}
