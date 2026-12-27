//! Place des corps dans un écoulement qui remplit la boîte ([`crate::Flow`]).

use engine_core::{Compute, DVec3};

use crate::{
    Grid,
    body::{Body, Immersion, covered, parts},
    flow::Faces,
};

/// Plus petite distance au bord d'un corps, en part de maille : le lien serait
/// démesuré.
const CLOSEST: f64 = 0.01;

/// Part libre sous laquelle une face est fermée.
const SEALED: f64 = 0.02;

/// Là où un corps impose sa valeur (vitesse ou température) à une grille de points.
#[derive(Debug, Clone, Default)]
pub(crate) struct Contact {
    /// Points dans le corps.
    pub(crate) covers: Vec<usize>,
    /// Points voisins du bord, et ce qu'il faut ajouter à la différence finie pour
    /// qu'elle compte la vraie distance au bord : `Σ (1/θ − 1) / h²` (1/m²).
    pub(crate) ties: Vec<(usize, f64)>,
}

/// Géométrie des corps, valable tant qu'ils ne bougent pas.
#[derive(Debug, Clone, Default)]
pub(crate) struct Obstacle {
    pub(crate) immersion: Immersion,
    /// Part libre de chaque maille ; vide sans corps.
    open: Vec<f64>,
    /// Pour chaque corps, les faces de chaque axe.
    pub(crate) faces: Vec<[Contact; 3]>,
    /// Pour chaque corps qui a une température, les mailles.
    pub(crate) cells: Vec<Contact>,
    /// Part de chaque face que la chaleur peut traverser ; vide : toute la face.
    passes: Faces,
}

impl Obstacle {
    pub(crate) fn new(grid: &Grid, compute: &Compute, bodies: &[Body]) -> Self {
        if bodies.is_empty() {
            return Self::default();
        }
        let immersion = Immersion::new(grid, compute, bodies).seal(SEALED);
        let (size, parts) = (DVec3::from_array(grid.spacing), parts(grid));
        let mut open = vec![1.0; grid.len()];
        for body in bodies {
            let cells = body.cells_within(grid, 0.5 * size.length());
            let shares = compute.map_from(64, cells.len(), |k| {
                covered(body, grid.cell_center(cells[k]), size, parts)
            });
            for (i, share) in cells.into_iter().zip(shares) {
                open[i] = (open[i] - share).max(0.0);
            }
        }
        let mut passes: Faces = Default::default();
        if bodies.iter().any(|b| b.capacity.is_none()) {
            passes = std::array::from_fn(|_| vec![1.0; grid.len()]);
            for (body, covers) in bodies.iter().zip(&immersion.covers) {
                if body.capacity.is_none() {
                    for &(axis, i, share) in covers {
                        passes[axis][i] -= share;
                    }
                }
            }
        }
        let faces = std::array::from_fn::<_, 3, _>(|axis| {
            contacts(
                grid,
                compute,
                bodies,
                |i| grid.face_center(axis, i),
                |i| !grid.is_wall_face(axis, grid.coordinates(i)[axis]),
            )
        });
        let mut cells = contacts(grid, compute, bodies, |i| grid.cell_center(i), |_| true);
        for (contact, body) in cells.iter_mut().zip(bodies) {
            if body.capacity.is_none() {
                *contact = Contact::default();
            }
        }
        let [mut x, mut y, mut z] = faces.map(Vec::into_iter);
        let faces = (0..bodies.len())
            .map(|_| [&mut x, &mut y, &mut z].map(|axis| axis.next().unwrap_or_default()))
            .collect();
        Self {
            immersion,
            open,
            faces,
            cells,
            passes,
        }
    }

    /// Part libre de la maille.
    pub(crate) fn open(&self, i: usize) -> f64 {
        self.open.get(i).copied().unwrap_or(1.0)
    }

    /// Part de la face basse que la chaleur peut traverser.
    pub(crate) fn passes(&self, axis: usize, i: usize) -> f64 {
        self.passes[axis].get(i).copied().unwrap_or(1.0)
    }
}

/// Contacts de chaque corps avec les points `place(i)` désignés par `counts`. Un
/// point appartient au corps le plus proche.
pub(crate) fn contacts(
    grid: &Grid,
    compute: &Compute,
    bodies: &[Body],
    place: impl Fn(usize) -> DVec3 + Sync + Send,
    counts: impl Fn(usize) -> bool,
) -> Vec<Contact> {
    /// Loin de tout corps.
    const FAR: (f64, usize) = (f64::MAX, usize::MAX);
    let widest = (0..3)
        .filter(|&a| !grid.is_invariant(a))
        .map(|a| grid.spacing[a])
        .fold(0.0, f64::max);
    let mut nearest = vec![FAR; grid.len()];
    for (rank, body) in bodies.iter().enumerate() {
        let cells = body.cells_within(grid, widest);
        let distances = compute.map_from(64, cells.len(), |k| {
            let x = place(cells[k]);
            if body.is_beyond(x, 1.01 * widest) {
                f64::MAX
            } else {
                body.distance(x).0
            }
        });
        for (i, distance) in cells.into_iter().zip(distances) {
            if distance < nearest[i].0 {
                nearest[i] = (distance, rank);
            }
        }
    }
    let mut contacts = vec![Contact::default(); bodies.len()];
    for i in (0..grid.len()).filter(|&i| nearest[i].0 < f64::MAX && counts(i)) {
        let (distance, rank) = nearest[i];
        if distance <= 0.0 {
            contacts[rank].covers.push(i);
            continue;
        }
        for a in (0..3).filter(|&a| !grid.is_invariant(a)) {
            for forward in [false, true] {
                let inside = (grid.neighbor(i, a, forward)).filter(|&j| nearest[j].0 <= 0.0);
                let Some(j) = inside else { continue };
                // Le bord coupe le segment là où la distance s'annule.
                let part = (distance / (distance - nearest[j].0)).max(CLOSEST);
                let more = (1.0 / part - 1.0) / (grid.spacing[a] * grid.spacing[a]);
                match contacts[nearest[j].1].ties.last_mut() {
                    Some((last, tie)) if *last == i => *tie += more,
                    _ => contacts[nearest[j].1].ties.push((i, more)),
                }
            }
        }
    }
    contacts
}
