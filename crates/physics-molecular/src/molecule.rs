//! Construire une molécule : des atomes, des liaisons, et les valences pour garde-fou.

use std::fmt;

use engine_core::DVec3;

use crate::{ANGSTROM, DALTON, Element};

/// Plus d'atomes rendraient l'édition lente : toutes les paires sont calculées.
pub const MAX_ATOMS: usize = 60;

/// Un atome placé.
#[derive(Debug, Clone, Copy)]
pub struct Atom {
    /// Son élément.
    pub element: &'static Element,
    /// Position dans le référentiel de la molécule, m.
    pub position: DVec3,
    /// Charge formelle, en charges élémentaires : un ion.
    pub charge: i32,
}

/// Une liaison covalente entre deux atomes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bond {
    /// Premier atome.
    pub a: usize,
    /// Second atome.
    pub b: usize,
    /// Simple, double ou triple : 1, 2 ou 3.
    pub order: u32,
}

/// Pourquoi une construction est refusée.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// L'atome désigné n'existe pas.
    NoAtom,
    /// L'ordre d'une liaison est 1, 2 ou 3.
    Order,
    /// Un atome n'a plus assez de valence libre, ou déjà trop de voisins.
    Valence,
    /// La molécule est pleine.
    Full,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoAtom => "atome inexistant",
            Self::Order => "liaison simple, double ou triple seulement",
            Self::Valence => "plus de liaison possible sur cet atome",
            Self::Full => "molecule pleine",
        })
    }
}

impl std::error::Error for Error {}

/// Des atomes et leurs liaisons. Plusieurs morceaux non liés sont permis.
#[derive(Debug, Clone, Default)]
pub struct Molecule {
    atoms: Vec<Atom>,
    bonds: Vec<Bond>,
}

impl Molecule {
    /// Aucun atome.
    pub fn new() -> Self {
        Self::default()
    }

    /// Les atomes.
    pub fn atoms(&self) -> &[Atom] {
        &self.atoms
    }

    /// Les liaisons.
    pub fn bonds(&self) -> &[Bond] {
        &self.bonds
    }

    /// Ajoute un atome libre, à côté des autres.
    pub fn add(&mut self, element: &'static Element) -> Result<usize, Error> {
        if self.atoms.len() >= MAX_ATOMS {
            return Err(Error::Full);
        }
        let far = self.atoms.iter().map(|a| a.position.x).reduce(f64::max);
        let x = far.map_or(0.0, |x| x + 3.5 * ANGSTROM);
        self.atoms.push(Atom {
            element,
            position: DVec3::new(x, 0.0, 0.0),
            charge: 0,
        });
        Ok(self.atoms.len() - 1)
    }

    /// Pose un atome de charge `charge` à une position donnée (m), sans liaison : pour
    /// relire une molécule enregistrée.
    pub fn insert(
        &mut self,
        element: &'static Element,
        charge: i32,
        position: DVec3,
    ) -> Result<usize, Error> {
        let index = self.add(element)?;
        self.atoms[index].charge = charge;
        self.atoms[index].position = position;
        Ok(index)
    }

    /// Ajoute un atome lié à `parent`, du côté le plus dégagé. La position n'est
    /// qu'un départ : [`crate::relax`] trouve la forme.
    pub fn attach(
        &mut self,
        parent: usize,
        element: &'static Element,
        order: u32,
    ) -> Result<usize, Error> {
        self.allows(parent, order)?;
        if element.valences.last().is_none_or(|&v| v < order) {
            return Err(Error::Valence);
        }
        let from = self.atoms[parent].position;
        let away: Vec<DVec3> = self
            .neighbours(parent)
            .map(|(n, _)| (self.atoms[n].position - from).normalize_or_zero())
            .collect();
        // Un second voisin se pose coudé : aligné, il serait sur un col d'énergie où la
        // torsion n'est pas définie. Le soufre, qui peut en avoir six, fait exception.
        let direction = match *away.as_slice() {
            [] => DVec3::X,
            [only]
                if self.atoms[parent].element.symbol != "S"
                    && !self.atoms[parent].element.metal =>
            {
                let side = only.any_orthonormal_vector();
                let (sin, cos) = 115f64.to_radians().sin_cos();
                only * cos + side * sin
            }
            _ => freest(&away),
        };
        let index = self.add(element)?;
        // Un léger écart, différent à chaque atome, évite les formes plates piégées.
        let k = index as f64;
        let nudge = DVec3::new((1.7 * k).sin(), (2.3 * k).sin(), (3.1 * k).cos());
        self.atoms[index].position = from + (direction + 0.1 * nudge) * 1.3 * ANGSTROM;
        self.bonds.push(Bond {
            a: parent,
            b: index,
            order,
        });
        Ok(index)
    }

    /// Lie deux atomes présents (ferme un cycle), ou change l'ordre de leur liaison.
    pub fn bond(&mut self, a: usize, b: usize, order: u32) -> Result<(), Error> {
        if a == b || a >= self.atoms.len() || b >= self.atoms.len() {
            return Err(Error::NoAtom);
        }
        let old = self.bonds.iter().position(|bond| bond.links(a, b));
        let taken = old.map(|i| self.bonds.remove(i));
        let checked = self.allows(a, order).and_then(|()| self.allows(b, order));
        match checked {
            Ok(()) => self.bonds.push(Bond { a, b, order }),
            Err(error) => {
                self.bonds.extend(taken);
                return Err(error);
            }
        }
        Ok(())
    }

    /// Retire un atome et ses liaisons ; les atomes suivants changent de numéro.
    pub fn remove(&mut self, index: usize) -> Result<(), Error> {
        if index >= self.atoms.len() {
            return Err(Error::NoAtom);
        }
        self.atoms.remove(index);
        self.bonds.retain(|b| b.a != index && b.b != index);
        for bond in &mut self.bonds {
            bond.a -= usize::from(bond.a > index);
            bond.b -= usize::from(bond.b > index);
        }
        Ok(())
    }

    /// Met des hydrogènes sur les valences libres des non-métaux. Rend le nombre
    /// ajouté.
    pub fn fill_hydrogens(&mut self) -> Result<usize, Error> {
        let hydrogen = &crate::ELEMENTS[0];
        let mut added = 0;
        for i in 0..self.atoms.len() {
            for _ in 0..self.free_valence(i) {
                self.attach(i, hydrogen, 1)?;
                added += 1;
            }
        }
        Ok(added)
    }

    /// Donne la charge `charge` à un atome, si ses liaisons le permettent.
    pub fn set_charge(&mut self, index: usize, charge: i32) -> Result<(), Error> {
        let atom = self.atoms.get(index).ok_or(Error::NoAtom)?;
        let most = atom
            .element
            .valences_when(charge)
            .last()
            .copied()
            .unwrap_or(0);
        if self.used_valence(index) > most {
            return Err(Error::Valence);
        }
        self.atoms[index].charge = charge;
        Ok(())
    }

    /// Charge totale, en charges élémentaires.
    pub fn net_charge(&self) -> i32 {
        self.atoms.iter().map(|a| a.charge).sum()
    }

    /// Électrons seuls : les liaisons qui manquent. Non nul pour un radical.
    pub fn unpaired(&self) -> u32 {
        (0..self.atoms.len()).map(|i| self.free_valence(i)).sum()
    }

    /// Les morceaux non liés entre eux : numéros de leurs atomes.
    pub fn fragments(&self) -> Vec<Vec<usize>> {
        let mut seen = vec![false; self.atoms.len()];
        let mut fragments = Vec::new();
        for start in 0..self.atoms.len() {
            if seen[start] {
                continue;
            }
            seen[start] = true;
            let mut group = vec![start];
            let mut next = 0;
            while next < group.len() {
                for (n, _) in self.neighbours(group[next]) {
                    if !seen[n] {
                        seen[n] = true;
                        group.push(n);
                    }
                }
                next += 1;
            }
            fragments.push(group);
        }
        fragments
    }

    /// Vrai si la liaison entre `a` et `b` est dans un cycle.
    pub fn in_ring(&self, a: usize, b: usize) -> bool {
        let mut seen = vec![false; self.atoms.len()];
        let mut stack = vec![a];
        seen[a] = true;
        while let Some(at) = stack.pop() {
            for (n, _) in self.neighbours(at) {
                if n == b && at != a {
                    return true;
                }
                if !seen[n] && n != b {
                    seen[n] = true;
                    stack.push(n);
                }
            }
        }
        false
    }

    /// Retire la liaison entre deux atomes.
    pub(crate) fn unbond(&mut self, a: usize, b: usize) {
        self.bonds.retain(|bond| !bond.links(a, b));
    }

    /// Les voisins d'un atome, avec l'ordre de la liaison.
    pub fn neighbours(&self, index: usize) -> impl Iterator<Item = (usize, u32)> + '_ {
        self.bonds.iter().filter_map(move |b| {
            if b.a == index {
                Some((b.b, b.order))
            } else if b.b == index {
                Some((b.a, b.order))
            } else {
                None
            }
        })
    }

    /// Somme des ordres des liaisons d'un atome.
    pub fn used_valence(&self, index: usize) -> u32 {
        self.neighbours(index).map(|(_, order)| order).sum()
    }

    /// Liaisons qui manquent pour atteindre la plus petite valence suffisante. Zéro pour
    /// un métal, qui n'en exige aucune.
    pub fn free_valence(&self, index: usize) -> u32 {
        let atom = self.atoms[index];
        if atom.element.metal || atom.element.symbol == "Xe" {
            return 0;
        }
        let used = self.used_valence(index);
        let valences = atom.element.valences_when(atom.charge);
        (valences.iter().find(|&&v| v >= used)).map_or(0, |&v| v - used)
    }

    /// Doublets non liants : électrons externes restants, par paires.
    pub fn lone_pairs(&self, index: usize) -> u32 {
        let atom = self.atoms[index];
        if atom.element.metal {
            return 0;
        }
        let outer = atom.element.outer_electrons() as i32;
        let left = outer - atom.charge - self.used_valence(index) as i32;
        left.max(0) as u32 / 2
    }

    /// Formule brute, à la manière de Hill : carbone, hydrogène, puis l'alphabet.
    pub fn formula(&self) -> String {
        let mut symbols: Vec<&str> = self.atoms.iter().map(|a| a.element.symbol).collect();
        let carbon = symbols.contains(&"C");
        symbols.sort_by_key(|&s| match s {
            "C" if carbon => (0, s),
            "H" if carbon => (1, s),
            _ => (2, s),
        });
        symbols
            .chunk_by(|a, b| a == b)
            .map(|run| match run.len() {
                1 => run[0].to_string(),
                n => format!("{}{n}", run[0]),
            })
            .collect()
    }

    /// Masse d'une molécule, kg.
    pub fn mass(&self) -> f64 {
        self.atoms.iter().map(|a| a.element.mass * DALTON).sum()
    }

    /// Place l'origine au centre de masse.
    pub(crate) fn centre(&mut self) {
        let total: f64 = self.atoms.iter().map(|a| a.element.mass).sum();
        let middle: DVec3 = (self.atoms.iter())
            .map(|a| a.position * (a.element.mass / total))
            .sum();
        self.atoms.iter_mut().for_each(|a| a.position -= middle);
    }

    pub(crate) fn place(&mut self, positions: impl Iterator<Item = DVec3>) {
        for (atom, position) in self.atoms.iter_mut().zip(positions) {
            atom.position = position;
        }
    }

    /// Vrai si `index` peut recevoir une liaison de plus de cet ordre.
    fn allows(&self, index: usize, order: u32) -> Result<(), Error> {
        if !(1..=3).contains(&order) {
            return Err(Error::Order);
        }
        let atom = self.atoms.get(index).ok_or(Error::NoAtom)?;
        let max = atom
            .element
            .valences_when(atom.charge)
            .last()
            .copied()
            .unwrap_or(0);
        // Au-delà de six voisins, aucune forme n'est prévue.
        let crowded = self.neighbours(index).count() >= 6;
        if self.used_valence(index) + order > max || crowded {
            return Err(Error::Valence);
        }
        Ok(())
    }
}

/// Parmi 200 directions réparties sur la sphère, la plus loin de toutes les liaisons.
fn freest(taken: &[DVec3]) -> DVec3 {
    let crowding = |d: DVec3| taken.iter().map(|t| t.dot(d)).fold(-1.0, f64::max);
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..200)
        .map(|i| {
            let z = 1.0 - (f64::from(i) + 0.5) / 100.0;
            let (sin, cos) = (golden * f64::from(i)).sin_cos();
            let flat = (1.0 - z * z).sqrt();
            DVec3::new(flat * cos, flat * sin, z)
        })
        .min_by(|&a, &b| crowding(a).total_cmp(&crowding(b)))
        .expect("des directions")
}

impl Bond {
    fn links(self, a: usize, b: usize) -> bool {
        (self.a, self.b) == (a, b) || (self.a, self.b) == (b, a)
    }
}
