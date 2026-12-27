//! Pièces rangées par zones, pour qu'un rayon ne teste que celles sur son chemin : un
//! arbre de boîtes, parcouru par `advance` dans `tracer.wgsl`.
//!
//! Les boîtes sont rangées dans l'ordre du parcours, un parent avant ses enfants ;
//! chacune donne le rang de celle qui suit tout son contenu. Le parcours n'a donc pas
//! besoin de pile (Smits 1998, « Efficiency issues for ray tracing », cité de mémoire).

use engine_core::DVec3;

use crate::tracer::Row;

/// Pièces par feuille au plus ; 7 au plus dans le codage de [`rows`].
const LEAF: usize = 2;

/// Boîte alignée sur les axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Zone {
    pub low: DVec3,
    pub high: DVec3,
}

impl Zone {
    pub fn around(points: impl Iterator<Item = DVec3>) -> Self {
        let empty = Self {
            low: DVec3::INFINITY,
            high: DVec3::NEG_INFINITY,
        };
        points.fold(empty, |zone, point| Self {
            low: zone.low.min(point),
            high: zone.high.max(point),
        })
    }

    fn join(self, other: Self) -> Self {
        Self {
            low: self.low.min(other.low),
            high: self.high.max(other.high),
        }
    }

    /// Un peu plus grande : la carte calcule en `f32`.
    fn loose(self) -> Self {
        let far = self.low.abs().max(self.high.abs()).max_element();
        let margin = DVec3::splat(1e-4 * (1.0 + far));
        Self {
            low: self.low - margin,
            high: self.high + margin,
        }
    }
}

/// Boîte de l'arbre.
#[derive(Debug, Clone, Copy)]
struct Node {
    zone: Zone,
    /// Rang de la boîte qui suit tout le contenu de celle-ci.
    skip: usize,
    /// Première pièce et nombre de pièces ; zéro si la boîte en contient d'autres.
    pieces: (usize, usize),
}

/// Range les pièces de ces boîtes. Retourne leur nouvel ordre et les cases de
/// l'arbre, deux par boîte ; `first` : nombre de pièces placées avant elles.
pub fn sort(zones: &[Zone], first: usize) -> (Vec<usize>, Vec<Row>) {
    let mut order: Vec<usize> = (0..zones.len()).collect();
    let mut nodes = Vec::new();
    if !order.is_empty() {
        split(zones, &mut order, first, &mut nodes);
    }
    let rows = nodes.iter().flat_map(rows).collect();
    (order, rows)
}

fn split(zones: &[Zone], order: &mut [usize], first: usize, nodes: &mut Vec<Node>) {
    let zone = order.iter().map(|&i| zones[i]).reduce(Zone::join);
    let Some(zone) = zone else {
        return;
    };
    let rank = nodes.len();
    let leaf = order.len() <= LEAF;
    nodes.push(Node {
        zone,
        skip: 0,
        pieces: if leaf { (first, order.len()) } else { (0, 0) },
    });
    if !leaf {
        // En deux moitiés égales, là où les centres s'étalent le plus.
        let center = |i: usize| zones[i].low + zones[i].high;
        let spread = Zone::around(order.iter().map(|&i| center(i)));
        let size = spread.high - spread.low;
        let axis = (0..3)
            .max_by(|&a, &b| size[a].total_cmp(&size[b]))
            .unwrap_or(0);
        let middle = order.len() / 2;
        order.select_nth_unstable_by(middle, |&a, &b| {
            center(a)[axis].total_cmp(&center(b)[axis]).then(a.cmp(&b))
        });
        let (below, above) = order.split_at_mut(middle);
        split(zones, below, first, nodes);
        split(zones, above, first + middle, nodes);
    }
    nodes[rank].skip = nodes.len();
}

/// Les nombres entiers restent exacts en `f32` jusqu'à 16 millions, soit 2 millions
/// de pièces.
fn rows(node: &Node) -> [Row; 2] {
    let Zone { low, high } = node.zone.loose();
    let (first, count) = node.pieces;
    [
        crate::tracer::row(low, node.skip as f64),
        crate::tracer::row(high, (8 * first + count) as f64),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_piece_is_in_one_leaf_inside_all_its_boxes() {
        for count in [0, 1, 2, 3, 100, 1000] {
            // Des boîtes éparpillées, dont plusieurs au même endroit.
            let zones: Vec<Zone> = (0..count)
                .map(|i| {
                    let part = |k: usize| ((i / 2 * k) % 97) as f64;
                    let low = DVec3::new(part(31), part(57), part(13));
                    Zone {
                        low,
                        high: low + DVec3::new(1.0, 2.0, 0.5),
                    }
                })
                .collect();
            let mut order: Vec<usize> = (0..count).collect();
            let mut nodes = Vec::new();
            split(&zones, &mut order, 5, &mut nodes);
            let mut found = vec![0; count];
            for (rank, node) in nodes.iter().enumerate() {
                assert!(node.skip > rank && node.skip <= nodes.len());
                for inside in &nodes[rank..node.skip] {
                    let (first, amount) = inside.pieces;
                    for place in first..first + amount {
                        let zone = zones[order[place - 5]];
                        assert_eq!(node.zone.join(zone), node.zone);
                        found[place - 5] += usize::from(inside.skip == rank + 1);
                    }
                }
            }
            assert!(found.iter().all(|&times| times == 1), "{found:?}");
        }
    }
}
