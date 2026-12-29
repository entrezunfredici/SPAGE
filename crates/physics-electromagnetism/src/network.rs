//! Courants continus d'un réseau : lois de Kirchhoff et d'Ohm, par les potentiels des nœuds.

use std::collections::{BTreeMap, BTreeSet};

use crate::ElectricError;

/// Une branche entre deux nœuds : une résistance, et une source en série s'il y en a une.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Branch {
    /// Nœud de départ et nœud d'arrivée. Un courant positif va du premier au second.
    pub ends: [usize; 2],
    /// Résistance, en Ω, strictement positive.
    pub resistance: f64,
    /// Tension de la source, en V ; positive, elle pousse le courant vers l'arrivée.
    pub emf: f64,
}

/// L'état d'un réseau.
#[derive(Debug, Clone, PartialEq)]
pub struct Flow {
    /// Potentiel de chaque nœud, en V. Dans chaque partie reliée, un nœud vaut zéro.
    pub potentials: Vec<f64>,
    /// Courant de chaque branche, en A.
    pub currents: Vec<f64>,
    /// Nœud de référence de chaque nœud : le même pour deux nœuds reliés.
    pub islands: Vec<usize>,
}

/// Un nœud éliminé : ses voisins et leurs conductances, leur somme, et le courant reçu.
struct Removed {
    node: usize,
    links: BTreeMap<usize, f64>,
    total: f64,
    fed: f64,
}

/// Potentiels et courants d'un réseau de `nodes` nœuds, dont le nœud `i` reçoit en plus le
/// courant `fed[i]` (A) ; ces courants sont de somme nulle dans chaque partie reliée.
///
/// À chaque nœud, la somme des courants est nulle : `Σ (Vᵢ − Vⱼ + E)/R = 0`. Les nœuds sont
/// éliminés un à un, le moins relié d'abord : ses voisins, de conductances `gᵢ` et `gⱼ`, gardent
/// entre eux `gᵢ gⱼ / Σg` (étoile-polygone). Aucune soustraction de conductances : des
/// résistances très inégales ne font pas perdre de chiffres.
pub fn solve(nodes: usize, branches: &[Branch], fed: &[f64]) -> Result<Flow, ElectricError> {
    if fed.len() != nodes || fed.iter().any(|current| !current.is_finite()) {
        return Err(ElectricError::InvalidInput("un courant fini par nœud"));
    }
    let mut fed = fed.to_vec();
    let mut near: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); nodes];
    for branch in branches {
        let [a, b] = branch.ends;
        if a >= nodes || b >= nodes || a == b {
            return Err(ElectricError::InvalidInput("deux nœuds différents"));
        }
        if !(branch.resistance.is_finite() && branch.resistance > 0.0 && branch.emf.is_finite()) {
            return Err(ElectricError::InvalidInput(
                "résistance strictement positive et tension finie",
            ));
        }
        let conductance = 1.0 / branch.resistance;
        *near[a].entry(b).or_default() += conductance;
        *near[b].entry(a).or_default() += conductance;
        fed[a] -= conductance * branch.emf;
        fed[b] += conductance * branch.emf;
    }
    let mut waiting: BTreeSet<(usize, usize)> = (0..nodes).map(|i| (near[i].len(), i)).collect();
    let mut removed = Vec::with_capacity(nodes);
    while let Some((_, node)) = waiting.pop_first() {
        let links = std::mem::take(&mut near[node]);
        let total: f64 = links.values().sum();
        for (&i, &g) in &links {
            waiting.remove(&(near[i].len(), i));
            near[i].remove(&node);
            for (&j, &other) in links.iter().filter(|(j, _)| **j != i) {
                *near[i].entry(j).or_default() += g * other / total;
            }
            fed[i] += fed[node] * g / total;
            waiting.insert((near[i].len(), i));
        }
        removed.push(Removed {
            node,
            links,
            total,
            fed: fed[node],
        });
    }
    let mut potentials = vec![0.0; nodes];
    let mut islands: Vec<usize> = (0..nodes).collect();
    for step in removed.iter().rev() {
        if let Some(&i) = step.links.keys().next() {
            islands[step.node] = islands[i];
            let pulled: f64 = step.links.iter().map(|(&i, g)| g * potentials[i]).sum();
            potentials[step.node] = (step.fed + pulled) / step.total;
        }
    }
    let currents = (branches.iter())
        .map(|branch| {
            let [a, b] = branch.ends.map(|end| potentials[end]);
            (a - b + branch.emf) / branch.resistance
        })
        .collect();
    Ok(Flow {
        potentials,
        currents,
        islands,
    })
}
