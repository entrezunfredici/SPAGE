//! L'eau versée n'importe où : un jet, puis une nappe qui coule sur le sol et les pièces
//! posées, bute contre les murs, porte ce qui flotte et mouille ce qui brûle. Voir
//! `.agents/knowledge/physics/fluid-dynamics/shallow-water.md`.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine_core::{DQuat, DVec3};
use physics_fluids::{FluidError, Panels, Shallow};
use physics_structures::PartId;

use super::{Drawn, GRAVITY, Mesh, TIME_STEP, Visual, water::WATER_MESH};
use crate::creations::Poured;
use crate::mesh::Vertex;
use crate::ray::Hitbox;

/// Numéro réservé à la surface de la nappe ; le bassin et ses bandes sont au-dessus.
pub const FLOOD_MESH: u64 = WATER_MESH - 16;

/// Nappe : mailles par côté, et leur côté (m).
const CELLS: usize = 200;
const SIDE: f64 = 0.1;
/// La nappe avance une fois tous les tant de pas de la scène.
const STRIDE: u64 = 2;
/// Eau à 20 °C : m²/s.
const VISCOSITY: f64 = 1.0e-6;
/// Frottement d'un sol lisse, et épaisseur d'une flaque : ordres de grandeur.
const FRICTION: f64 = 0.003;
const FILM: f64 = 0.003;
/// Une lance d'incendie de 900 L/min : débit (m³/s) et vitesse (m/s).
const RATE: f64 = 0.015;
const SPEED: f64 = 10.0;
/// Une goutte du jet tous les tant de pas, et son rayon à l'écran (m).
const BETWEEN: u64 = 2;
const DROP: f64 = 0.045;
/// Gouttes au plus, au-delà desquelles le jet attend.
const DROPS: usize = 400;
/// Une pièce est posée si elle est à moins de la première distance (m) de ce qui la
/// porte, et cesse de l'être au-delà de la seconde.
const RESTS: f64 = 0.005;
const LEAVES: f64 = 0.03;
/// Points sondés par côté de maille : une paroi de 5 cm ne fuit pas.
const PROBES: usize = 2;
/// Traînée d'un corps qui flotte, rapportée à ses faces tournées vers le courant.
const DRAG: f64 = 1.0;
/// Une poussée sous cette part du poids ne bouge pas une pièce posée, et la laisse dormir.
const SLIGHT: f64 = 0.05;
/// Eau retenue par une pièce mouillée au plus (kg/m²).
const HELD: f64 = 0.1;
/// Nappes au plus au-dessus du sol, sur les toits ; plus haut, l'eau traverse.
const ROOFS: usize = 4;
/// Sol des mailles qu'aucun toit ne couvre, en m : l'eau y tombe sans revenir.
const VOID: f64 = -1000.0;
/// L'eau qui tombe d'un toit part en gouttes d'au moins ce volume (m³), ou du second quand
/// il y a déjà beaucoup de gouttes.
const DRIP: f64 = 5e-5;
const GUSH: f64 = 1e-3;
/// Épaisseur à partir de laquelle la nappe se voit, en m, et mailles dessinées au plus.
const SEEN: f64 = 5e-4;
const DRAWN: usize = 5000;

/// Ce que l'eau doit savoir d'une pièce.
#[derive(Clone)]
pub struct Body {
    pub id: PartId,
    pub position: DVec3,
    pub orientation: DQuat,
    pub velocity: DVec3,
    pub spin: DVec3,
    /// En kg.
    pub mass: f64,
    pub hitbox: Arc<Hitbox>,
}

/// Eau en vol.
pub struct Drop {
    pub x: DVec3,
    pub v: DVec3,
    /// En m³.
    pub volume: f64,
    /// Entrée dans le bassin par le haut.
    inside: bool,
}

/// Dessus des pièces en hauteur, et l'eau qui y coule.
#[derive(Default)]
struct Roof {
    /// Hauteur (m) du dessus de chaque maille couverte, et la pièce qui la porte ; `None`
    /// pour un mur plus haut, qui fait partie du relief.
    tops: BTreeMap<usize, (f64, Option<PartId>)>,
    /// Créée quand de l'eau y tombe.
    water: Option<Shallow>,
    /// Eau passée par-dessus bord, pas encore en goutte : volume, impulsion, et hauteur.
    falling: BTreeMap<usize, (f64, DVec3, f64)>,
}

/// Mailles sous une pièce, avec le bas et le haut de la pièce au-dessus de chacune.
struct Columns {
    position: DVec3,
    orientation: DQuat,
    cells: Vec<(usize, f64, f64)>,
}

/// Obstacle qui n'est pas une pièce : coins bas et haut.
pub type Block = (DVec3, DVec3);

pub struct Flood {
    /// Ce qui coule : de l'eau, ou un liquide créé.
    liquid: Poured,
    water: Shallow,
    /// De bas en haut.
    roofs: Vec<Roof>,
    /// Coin de la nappe, en m.
    origin: DVec3,
    drops: Vec<Drop>,
    columns: BTreeMap<PartId, Columns>,
    panels: BTreeMap<PartId, Panels>,
    /// Pièces qui font partie du relief.
    grounded: BTreeSet<PartId>,
    /// Vrai pour une maille couverte par une pièce ou un obstacle.
    covered: Vec<bool>,
    fixed: Vec<Block>,
    /// Bassin de la scène, vitres comprises. Celui d'air laisse perdre l'eau.
    basin: Option<Block>,
    /// Gouttes tombées dans le liquide du bassin, à y verser, et volume qu'il a pris (m³).
    caught: Vec<Drop>,
    given: f64,
    /// Eau retenue par chaque pièce mouillée, en kg.
    wetted: BTreeMap<PartId, f64>,
    /// Eau versée, et tombée dans le bassin ou hors de la nappe, en m³.
    poured: f64,
    lost: f64,
    steps: u64,
    fresh: bool,
    compute: engine_core::Compute,
}

/// Une nappe sèche.
fn sheet(compute: engine_core::Compute) -> Result<Shallow, FluidError> {
    Ok(Shallow::new([CELLS; 2], SIDE, GRAVITY.length())?
        .with_friction(VISCOSITY, FRICTION)?
        .with_film(FILM)?
        .with_open_edges()
        .with_compute(compute))
}

/// Force (N) sur un point (m) d'une pièce.
pub type Push = (PartId, DVec3, DVec3);

impl Flood {
    /// Une nappe sèche centrée sur `center`.
    pub fn new(
        center: DVec3,
        fixed: Vec<Block>,
        basin: Option<Block>,
        compute: engine_core::Compute,
    ) -> Result<Self, FluidError> {
        let water = sheet(compute.clone())?;
        // Calée sur les mailles : les murs alignés sur la grille du jeu tombent juste.
        let corner = |x: f64| (x / SIDE).round() * SIDE - 0.5 * CELLS as f64 * SIDE;
        Ok(Self {
            liquid: Poured::WATER,
            covered: vec![false; water.len()],
            water,
            roofs: Vec::new(),
            compute,
            origin: DVec3::new(corner(center.x), corner(center.y), 0.0),
            drops: Vec::new(),
            columns: BTreeMap::new(),
            panels: BTreeMap::new(),
            grounded: BTreeSet::new(),
            fixed,
            basin,
            caught: Vec::new(),
            given: 0.0,
            wetted: BTreeMap::new(),
            poured: 0.0,
            lost: 0.0,
            steps: 0,
            fresh: true,
        })
    }

    /// La même nappe, pour un autre liquide. La viscosité reste celle de l'eau.
    pub fn of(mut self, liquid: Poured) -> Self {
        self.liquid = liquid;
        self
    }

    pub fn liquid(&self) -> Poured {
        self.liquid
    }

    fn cell(&self, x: DVec3) -> Option<usize> {
        let local = x - self.origin;
        self.water.cell_at([local.x, local.y])
    }

    /// Sol et niveau de l'eau d'une maille.
    fn levels(&self, i: usize) -> [f64; 2] {
        let bed = self.water.bed(i);
        [bed, bed + self.water.depth(i)]
    }

    /// Avance d'un pas de la scène ; `hose` : départ et direction du jet, s'il coule.
    /// `panels` donne la surface d'une pièce, `inside` le niveau du liquide dans le bassin de
    /// la scène ; les gouttes qui l'atteignent sont dans [`Self::take_caught`]. Rend les poussées de l'eau sur les pièces.
    pub fn step(
        &mut self,
        bodies: &[Body],
        hose: Option<(DVec3, DVec3)>,
        panels: impl Fn(PartId) -> Panels,
        inside: Option<impl Fn(DVec3) -> f64>,
    ) -> Result<Vec<Push>, FluidError> {
        self.steps += 1;
        self.panels
            .retain(|id, _| bodies.iter().any(|b| b.id == *id));
        if let Some((from, toward)) = hose
            && self.steps.is_multiple_of(BETWEEN)
            && self.drops.len() < DROPS
        {
            let volume = RATE * BETWEEN as f64 * TIME_STEP;
            self.poured += volume;
            self.drops.push(Drop {
                x: from,
                v: SPEED * toward,
                volume,
                inside: false,
            });
        }
        // Une pièce plongée dans le bassin n'est pas un relief : le bassin la connaît.
        let within = |b: &Body| {
            (self.basin).is_some_and(|(low, high)| {
                b.position.cmpge(low).all() && b.position.cmple(high).all()
            })
        };
        let outside: Vec<Body> = (bodies.iter()).filter(|b| !within(b)).cloned().collect();
        for body in bodies {
            (self.panels.entry(body.id)).or_insert_with(|| panels(body.id));
        }
        if self.steps.is_multiple_of(STRIDE) || self.fresh {
            self.relief(&outside)?;
        }
        let mut pushes = self.fly(bodies, inside)?;
        if self.steps.is_multiple_of(STRIDE) {
            self.water.advance(STRIDE as f64 * TIME_STEP)?;
            self.drip()?;
        }
        for body in &outside {
            pushes.extend(self.carry(body));
        }
        Ok(pushes)
    }

    /// Gouttes tombées dans le liquide du bassin depuis le dernier appel. À rendre toutes à
    /// [`Self::spill`].
    pub fn take_caught(&mut self) -> Vec<Drop> {
        std::mem::take(&mut self.caught)
    }

    /// Le bassin a pris une goutte, sauf `left` (m³), qui déborde du côté le plus proche.
    pub fn spill(&mut self, mut drop: Drop, left: f64) {
        self.given += drop.volume - left;
        let Some((low, high)) = self.basin.filter(|_| left > 0.0) else {
            return;
        };
        let gaps = [
            drop.x.x - low.x,
            high.x - drop.x.x,
            drop.x.y - low.y,
            high.y - drop.x.y,
        ];
        let side = (0..4).fold(0, |b, k| if gaps[k] < gaps[b] { k } else { b });
        let out = [low.x - SIDE, high.x + SIDE, low.y - SIDE, high.y + SIDE][side];
        drop.x[side / 2] = out;
        drop.x.z = high.z;
        (drop.v, drop.volume, drop.inside) = (DVec3::ZERO, left, false);
        self.drops.push(drop);
    }

    /// Retire l'eau des mailles que `holds` désigne d'après un point et les hauteurs du fond
    /// et de la surface (m) : elle est maintenant enfermée. Rend son volume, en m³.
    pub fn drain(&mut self, holds: impl Fn(DVec3, [f64; 2]) -> bool) -> f64 {
        /// Épaisseur laissée, en m.
        const DAMP: f64 = 1e-4;
        let origin = self.origin;
        let roofs = self.roofs.iter_mut().filter_map(|r| r.water.as_mut());
        let mut taken = 0.0;
        for water in std::iter::once(&mut self.water).chain(roofs) {
            for i in 0..water.len() {
                let (bed, depth) = (water.bed(i), water.depth(i));
                let [x, y] = water.center(i);
                if depth > DAMP && holds(origin + DVec3::new(x, y, bed), [bed, bed + depth]) {
                    taken += water.take(i).0;
                }
            }
        }
        self.lost += taken;
        taken
    }

    /// Rend `volume` (m³) d'eau enfermée, à partir des points `from`, à la vitesse `v` (m/s).
    pub fn release(&mut self, from: &[DVec3], v: DVec3, volume: f64) {
        let count = ((volume / GUSH).ceil() as usize).clamp(1, DROPS / 4);
        self.poured += volume;
        for x in from.iter().cycle().take(count) {
            self.drops.push(Drop {
                x: *x,
                v,
                volume: volume / count as f64,
                inside: false,
            });
        }
    }

    /// Eau prise par le bassin de la scène, en m³.
    #[cfg(test)]
    pub fn given(&self) -> f64 {
        self.given
    }

    /// Oublie une pièce, retirée ou dont la forme a changé.
    pub fn forget(&mut self, id: PartId) {
        self.panels.remove(&id);
        self.columns.remove(&id);
    }

    /// Refait le relief si une pièce a bougé.
    fn relief(&mut self, bodies: &[Body]) -> Result<(), FluidError> {
        let known = self.columns.len();
        let here: BTreeSet<PartId> = bodies.iter().map(|b| b.id).collect();
        self.columns.retain(|id, _| here.contains(id));

        self.wetted.retain(|id, _| here.contains(id));
        let mut changed = self.fresh || self.columns.len() != known;
        for body in bodies {
            let still = self.columns.get(&body.id).is_some_and(|old| {
                old.position.distance_squared(body.position) < 1e-6
                    && old.orientation.dot(body.orientation).abs() > 1.0 - 1e-6
            });
            if !still {
                let columns = self.sweep(body);
                self.columns.insert(body.id, columns);
                changed = true;
            }
        }
        if !changed {
            return Ok(());
        }
        self.fresh = false;
        let mut bed = vec![0.0; self.water.len()];
        self.covered.fill(false);
        for (low, high) in self.fixed.iter().chain(&self.basin) {
            for (i, bed) in bed.iter_mut().enumerate() {
                let [x, y] = self.water.center(i);
                let x = self.origin + DVec3::new(x, y, 0.0);
                let near = 0.5 * SIDE;
                if x.x > low.x - near
                    && x.x < high.x + near
                    && x.y > low.y - near
                    && x.y < high.y + near
                {
                    *bed = high.z.max(*bed);
                    self.covered[i] = true;
                }
            }
        }
        // De bas en haut : une pièce posée sur le relief en fait partie.
        let mut order: Vec<(f64, PartId)> = (self.columns.iter())
            .filter_map(|(id, columns)| {
                let low = columns.cells.iter().map(|c| c.1).reduce(f64::min)?;
                Some((low, *id))
            })
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut grounded = BTreeSet::new();
        let mut raised = Vec::new();
        for (_, id) in order {
            let cells = &self.columns[&id].cells;
            let gap = (cells.iter())
                .map(|&(i, low, _)| low - bed[i])
                .fold(f64::INFINITY, f64::min);
            let most = if self.grounded.contains(&id) {
                LEAVES
            } else {
                RESTS
            };
            if gap > most {
                raised.push(id);
                continue;
            }
            grounded.insert(id);
            // Une dalle sur deux murs couvre du vide : c'est aussi un toit.
            if (cells.iter()).any(|&(i, low, _)| low - bed[i] > LEAVES.max(0.5 * SIDE)) {
                raised.push(id);
            }
            for &(i, low, high) in cells {
                // Sous un surplomb, l'eau passe.
                if low - bed[i] <= LEAVES.max(0.5 * SIDE) {
                    bed[i] = high.max(bed[i]);
                    self.covered[i] = true;
                }
            }
        }
        self.grounded = grounded;
        self.cover(&raised, &bed)?;
        self.water.set_bed(&bed)
    }

    /// Range les pièces en hauteur `raised`, de bas en haut, en toits au-dessus du relief
    /// `bed`.
    fn cover(&mut self, raised: &[PartId], bed: &[f64]) -> Result<(), FluidError> {
        let mut layers: Vec<BTreeMap<usize, (f64, Option<PartId>)>> = Vec::new();
        for id in raised {
            let cells = &self.columns[id].cells;
            // Dans une nappe où elle ne surplombe rien, seule ou posée sur une autre pièce.
            let fits = |tops: &BTreeMap<usize, (f64, Option<PartId>)>| {
                (cells.iter()).all(|(i, low, _)| {
                    tops.get(i)
                        .is_none_or(|(top, _)| low - top <= LEAVES.max(0.5 * SIDE))
                })
            };
            let k = layers.iter().position(fits).unwrap_or(layers.len());
            if k == ROOFS {
                continue;
            }
            if k == layers.len() {
                layers.push(BTreeMap::new());
            }
            for &(i, _, high) in cells {
                let top = layers[k].entry(i).or_insert((high, Some(*id)));
                if high >= top.0 {
                    *top = (high, Some(*id));
                }
            }
        }
        while self.roofs.len() < layers.len() {
            self.roofs.push(Roof::default());
        }
        layers.resize_with(self.roofs.len(), BTreeMap::new);
        for (roof, mut tops) in self.roofs.iter_mut().zip(layers) {
            // Un mur qui dépasse du toit retient son eau.
            let lowest = tops.values().map(|t| t.0).fold(f64::INFINITY, f64::min);
            for (i, &covered) in self.covered.iter().enumerate() {
                if covered && bed[i] >= lowest {
                    let top = tops.entry(i).or_insert((bed[i], None));
                    top.0 = top.0.max(bed[i]);
                }
            }
            roof.tops = tops;
            roof.lay()?;
        }
        Ok(())
    }

    /// Fait couler l'eau des toits, et tomber en gouttes celle qui en passe le bord.
    fn drip(&mut self) -> Result<(), FluidError> {
        for roof in &mut self.roofs {
            roof.flow()?;
            let least = if self.drops.len() < DROPS { DRIP } else { GUSH };
            let slow = self.steps.is_multiple_of(32 * STRIDE);
            let water = &self.water;
            let (origin, drops) = (self.origin, &mut self.drops);
            roof.falling.retain(|&i, (volume, impulse, z)| {
                if *volume < least && !slow {
                    return true;
                }
                let [x, y] = water.center(i);
                drops.push(Drop {
                    x: origin + DVec3::new(x, y, *z),
                    v: *impulse / *volume,
                    volume: *volume,
                    inside: false,
                });
                false
            });
        }
        Ok(())
    }

    /// Verse sur le dessus d'une pièce touchée en `point` : toit, ou relief.
    fn wet_top(&mut self, i: usize, point: DVec3, drop: &Drop) -> Result<(), FluidError> {
        let velocity = [drop.v.x, drop.v.y];
        let gap = |roof: &Roof| {
            (roof.tops.get(&i)).map_or(f64::INFINITY, |(top, _)| (top - point.z).abs())
        };
        let nearest = (self.roofs.iter_mut()).min_by(|a, b| gap(a).total_cmp(&gap(b)));
        // Une face penchée monte de sa pente dans une maille.
        if let Some(roof) = nearest
            && gap(roof) <= SIDE
        {
            if roof.water.is_none() {
                roof.water = Some(sheet(self.compute.clone())?);
                roof.lay()?;
            }
            if let Some(water) = &mut roof.water {
                return water.pour(i, drop.volume, velocity);
            }
        }
        self.water.pour(i, drop.volume, velocity)
    }

    /// Bas et haut d'une pièce au-dessus de chaque maille qu'elle couvre.
    fn sweep(&self, body: &Body) -> Columns {
        let reach = self.panels[&body.id].reach();
        let mut cells = Vec::new();
        let local = body.position - self.origin;
        let range = |x: f64| {
            let low = ((x - reach) / SIDE).floor().max(0.0) as usize;
            let high = ((x + reach) / SIDE).ceil().clamp(0.0, CELLS as f64) as usize;
            low..high
        };
        let back = body.orientation.inverse();
        let far = body.position.z.abs() + reach + 1.0;
        for j in range(local.y) {
            for i in range(local.x) {
                let mut found: Option<(f64, f64)> = None;
                for k in 0..PROBES * PROBES {
                    let part = |k: usize| (k as f64 + 0.5) / PROBES as f64;
                    let at = DVec3::new(
                        (i as f64 + part(k % PROBES)) * SIDE,
                        (j as f64 + part(k / PROBES)) * SIDE,
                        0.0,
                    );
                    let at = self.origin + at - body.position;
                    let hit = |z: f64, way: DVec3| {
                        let from = back * at.with_z(z - body.position.z);
                        Some((body.hitbox.hit(from, back * way))?.0)
                    };
                    if let (Some(down), Some(up)) = (hit(far, -DVec3::Z), hit(-far, DVec3::Z)) {
                        let (low, high) = found.unwrap_or((f64::INFINITY, f64::NEG_INFINITY));
                        found = Some((low.min(up - far), high.max(far - down)));
                    }
                }
                cells.extend(found.map(|(low, high)| (i + CELLS * j, low, high)));
            }
        }
        Columns {
            position: body.position,
            orientation: body.orientation,
            cells,
        }
    }

    /// Fait voler les gouttes du jet, qui poussent et mouillent les pièces, puis tombent dans
    /// la nappe.
    fn fly(
        &mut self,
        bodies: &[Body],
        inside: Option<impl Fn(DVec3) -> f64>,
    ) -> Result<Vec<Push>, FluidError> {
        let mut pushes = Vec::new();
        let mut left = Vec::with_capacity(self.drops.len());
        for mut drop in std::mem::take(&mut self.drops) {
            let volume = drop.volume;
            let path = (drop.v + 0.5 * TIME_STEP * GRAVITY) * TIME_STEP;
            let (length, toward) = (path.length(), path.normalize_or_zero());
            let hit = (bodies.iter())
                .filter(|b| {
                    b.position.distance(drop.x) < self.panels[&b.id].reach() + length + SIDE
                })
                .filter_map(|b| {
                    let back = b.orientation.inverse();
                    let from = back * (drop.x - b.position);
                    let (distance, normal) = b.hitbox.hit(from, back * toward)?;
                    (distance <= length).then(|| (distance, b.orientation * normal, b))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            drop.v += TIME_STEP * GRAVITY;
            let Some((distance, normal, body)) = hit else {
                let above = drop.x.z;
                drop.x += path;
                if let (Some(level), Some((low, high))) = (&inside, self.basin) {
                    let within = drop.x.cmpge(low).all() && drop.x.cmple(high).all();
                    drop.inside |= within && above >= high.z;
                    if drop.inside {
                        // Une vitre l'arrête, et elle y coule.
                        let edge = DVec3::splat(DROP).with_z(0.0);
                        let kept = drop.x.clamp(low + edge, high.with_z(f64::MAX) - edge);
                        for a in (0..2).filter(|&a| kept[a] != drop.x[a]) {
                            drop.v[a] = 0.0;
                        }
                        drop.x = kept;
                        if drop.x.z <= level(drop.x) {
                            self.caught.push(drop);
                        } else {
                            left.push(drop);
                        }
                        continue;
                    }
                }
                let Some(i) = self.cell(drop.x) else {
                    self.lost += volume;
                    continue;
                };
                if let Some((_, high)) = self.basin
                    && above >= high.z
                    && self.is_fixed(drop.x)
                {
                    self.lost += volume;
                    continue;
                }
                if drop.x.z > self.levels(i)[1] {
                    left.push(drop);
                    continue;
                }
                let from_top = above >= self.water.bed(i) - 0.5 * DROP;
                if from_top || !self.covered[i] {
                    self.water.pour(i, volume, [drop.v.x, drop.v.y])?;
                } else if drop.x.z <= 0.0 || self.is_fixed(drop.x) {
                    // Arrivée par le côté : elle tombe au pied de l'obstacle.
                    let foot = self.foot(&drop).unwrap_or(i);
                    self.water.pour(foot, volume, [0.0; 2])?;
                } else {
                    // Elle frôle une pièce, sans la toucher.
                    left.push(drop);
                }
                continue;
            };
            // L'eau perd sa vitesse vers la pièce, et la lui donne.
            let point = drop.x + distance * toward;
            let relative = drop.v - body.velocity - body.spin.cross(point - body.position);
            let into = relative.dot(normal).min(0.0) * normal;
            pushes.push((
                body.id,
                point,
                self.liquid.density * volume / TIME_STEP * into,
            ));
            let area = self.panels[&body.id].area();
            let film = self.wetted.entry(body.id).or_default();
            *film = (*film + self.liquid.density * volume).min(HELD * area);
            // Elle ruisselle ensuite le long de la pièce.
            drop.x = point + 0.02 * normal;
            drop.v = 0.5 * (drop.v - into) + 0.3 * normal;
            if normal.z < 0.5 {
                left.push(drop);
            } else if drop.inside {
                self.caught.push(drop);
            } else if let Some(i) = self.cell(point) {
                self.wet_top(i, point, &drop)?;
            } else {
                self.lost += volume;
            }
        }
        self.drops = left;
        Ok(pushes)
    }

    /// Vrai si `x` est dans un obstacle fixe ou dans le bassin.
    fn is_fixed(&self, x: DVec3) -> bool {
        (self.fixed.iter().chain(&self.basin))
            .any(|(low, high)| x.cmpge(*low).all() && x.cmple(*high).all())
    }

    /// Première maille devant une face tournée vers `normal` dont le sol est plus bas que
    /// `center` ; `None` si la face est cachée.
    fn beside(&self, center: DVec3, normal: DVec3) -> Option<usize> {
        let flat = normal.with_z(0.0).normalize_or_zero();
        (1..=3)
            .filter_map(|k| self.cell(center + 0.6 * f64::from(k) * SIDE * flat))
            .find(|&i| self.water.bed(i) < center.z)
    }

    /// Maille au pied de l'obstacle contre lequel `drop` ruisselle, jamais son dessus.
    fn foot(&self, drop: &Drop) -> Option<usize> {
        // Le bas de sa chute peut être un peu sous le sol.
        let x = drop.x.with_z(drop.x.z.max(1e-3));
        // Rejetée par une pièce, elle s'en éloigne ; dans un obstacle fixe, elle y entre.
        let away = if self.is_fixed(drop.x) {
            -drop.v
        } else {
            drop.v
        };
        [away, -away, away.cross(DVec3::Z), DVec3::Z.cross(away)]
            .into_iter()
            .find_map(|way| self.beside(x, way))
    }

    /// Poussée de l'eau sur une pièce : pression au repos, et courant si elle flotte.
    fn carry(&self, body: &Body) -> Vec<Push> {
        let Some(columns) = self.columns.get(&body.id) else {
            return Vec::new();
        };
        let roof = self.load(body);
        let grounded = self.grounded.contains(&body.id);
        // Épaisseur d'eau sur le dessus d'une pièce posée.
        let above = |center: DVec3| {
            (self.cell(center))
                .filter(|&i| grounded && (self.water.bed(i) - center.z).abs() < 0.5 * SIDE)
                .map(|i| self.water.depth(i))
        };
        // Mailles autour de la pièce, à son pied.
        let mut around: Vec<([f64; 2], f64)> = Vec::new();
        let mut wet = false;
        let mut seen = BTreeSet::new();
        for &(i, low, high) in &columns.cells {
            wet |= above(self.top(i, high)).is_some_and(|depth| depth > 1e-3);
            let foot = low + (0.5 * (high - low)).min(0.01);
            let (x, y) = (i % CELLS, i / CELLS);
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (2, 1), (1, 2)] {
                let (Some(x), Some(y)) = ((x + dx).checked_sub(1), (y + dy).checked_sub(1)) else {
                    continue;
                };
                // (1, 1) est la maille même.
                let j = x + CELLS * y;
                if x < CELLS && y < CELLS && self.water.bed(j) < foot && seen.insert(j) {
                    let level = self.levels(j)[1];
                    wet |= level > low + 1e-3 && self.water.depth(j) > 1e-3;
                    around.push((self.water.center(j), level));
                }
            }
        }
        if !wet {
            return roof;
        }
        let weigh =
            |level: f64, z: f64| self.liquid.density * GRAVITY.length() * (level - z).max(0.0);
        // Sous une pièce posée, la pression passe d'un bord à l'autre.
        let below = |center: DVec3| {
            let at = center - self.origin;
            let (sum, all) = around
                .iter()
                .fold((0.0, 0.0), |(sum, all), ([x, y], level)| {
                    let share = 1.0 / ((at.x - x).powi(2) + (at.y - y).powi(2) + 1e-4);
                    (sum + share * level, all + share)
                });
            if all > 0.0 { sum / all } else { VOID }
        };
        let pressure = |center: DVec3, normal: DVec3| {
            if normal.z > 0.7
                && let Some(depth) = above(center)
            {
                return self.liquid.density * GRAVITY.length() * depth;
            }
            let (level, cell) = if normal.z.abs() > 0.7 {
                (below(center), self.cell(center))
            } else {
                let Some(i) = self.beside(center, normal) else {
                    return 0.0;
                };
                (self.levels(i)[1], Some(i))
            };
            let still = weigh(level, center.z);
            if still == 0.0 || grounded {
                return still;
            }
            let [u, v] = cell.map_or([0.0; 2], |i| self.water.velocity(i));
            let own = body.velocity + body.spin.cross(center - body.position);
            let against = (DVec3::new(u, v, 0.0) - own).dot(-normal);
            still + 0.5 * DRAG * self.liquid.density * against * against.abs()
        };
        let mut loads = self.panels[&body.id].loads(body.position, body.orientation, pressure);
        let total: DVec3 = loads.iter().map(|(_, force)| *force).sum();
        let weight = body.mass * GRAVITY.length();
        if grounded && total.length() < SLIGHT * weight {
            return roof;
        }
        // Un pas de courant ne renverse pas la vitesse d'une pièce très légère.
        let most = weight + 0.5 * body.mass * (body.velocity.length() + 1.0) / TIME_STEP;
        if total.length() > most {
            let share = most / total.length();
            loads.iter_mut().for_each(|(_, force)| *force *= share);
        }
        (loads.into_iter())
            .map(|(point, force)| (body.id, point, force))
            .chain(roof)
            .collect()
    }

    /// Point à la hauteur `z` au centre de la maille `i`.
    fn top(&self, i: usize, z: f64) -> DVec3 {
        let [x, y] = self.water.center(i);
        self.origin + DVec3::new(x, y, z)
    }

    /// Poids de l'eau qui se tient sur une pièce en hauteur.
    fn load(&self, body: &Body) -> Vec<Push> {
        let (mut mass, mut moment) = (0.0, DVec3::ZERO);
        for roof in &self.roofs {
            let Some(water) = &roof.water else { continue };
            for &(i, ..) in &self.columns[&body.id].cells {
                if let Some(&(z, Some(id))) = roof.tops.get(&i)
                    && id == body.id
                {
                    let own = self.liquid.density * SIDE * SIDE * water.depth(i);
                    mass += own;
                    moment += own * self.top(i, z);
                }
            }
        }
        if mass * GRAVITY.length() < 1e-3 {
            return Vec::new();
        }
        vec![(body.id, moment / mass, mass * GRAVITY)]
    }

    /// Part de la surface d'une pièce que l'eau mouille : tout si la nappe couvre `at`, le
    /// quart bas de la pièce.
    pub fn wet(&self, id: PartId, at: DVec3) -> f64 {
        // Un liquide créé porte les pièces, mais ne les refroidit ni ne les attaque.
        if !self.liquid.water {
            return 0.0;
        }
        let columns = self.columns.get(&id);
        let deep = columns.is_some_and(|columns| {
            (columns.cells.iter())
                .filter_map(|&(i, ..)| {
                    let x = self.water.center(i);
                    let toward = [x[0] + self.origin.x - at.x, x[1] + self.origin.y - at.y];
                    let out = DVec3::new(toward[0], toward[1], 0.0);
                    self.beside(at + out, out)
                })
                .any(|i| self.levels(i)[1] > at.z && self.water.depth(i) > 1e-3)
        });
        if deep {
            return 1.0;
        }
        let film = self.wetted.get(&id).copied().unwrap_or(0.0);
        let area = self.panels.get(&id).map_or(1.0, Panels::area);
        (film / (HELD * area)).min(1.0)
    }

    /// Une pièce chaude a fait bouillir `mass` (kg) de l'eau qui la mouille.
    pub fn dry(&mut self, id: PartId, mass: f64) {
        if let Some(film) = self.wetted.get_mut(&id) {
            *film -= mass;
            if *film <= 0.0 {
                self.wetted.remove(&id);
            }
        }
    }

    /// Eau versée ; sur le sol et en vol ; partie (m³).
    #[cfg(test)]
    pub fn balance(&self) -> [f64; 3] {
        let flying: f64 = self.drops.iter().map(|drop| drop.volume).sum();
        let flying = flying + self.aloft();
        let away = self.lost + self.water.drained();
        [self.poured, self.water.volume() + flying + self.given, away]
    }

    /// Verse d'un coup `volume` (m³) sur la maille du point `x`.
    #[cfg(test)]
    pub fn drop_bucket(&mut self, x: DVec3, volume: f64) {
        let i = self.cell(x).unwrap();
        self.water.pour(i, volume, [0.0; 2]).unwrap();
        self.poured += volume;
    }

    /// Niveau de l'eau à la verticale de `x`, en m, et épaisseur.
    #[cfg(test)]
    pub fn level_at(&self, x: DVec3) -> (f64, f64) {
        let i = self.cell(x).unwrap();
        (self.levels(i)[1], self.water.depth(i))
    }

    /// Eau sur les toits ou qui en tombe, en m³.
    pub fn aloft(&self) -> f64 {
        (self.roofs.iter())
            .map(|roof| {
                roof.water.as_ref().map_or(0.0, Shallow::volume)
                    + roof.falling.values().map(|f| f.0).sum::<f64>()
            })
            .sum()
    }

    /// Ce que l'écran dit de l'eau.
    pub fn lines(&self) -> Vec<String> {
        let deepest = (0..self.water.len())
            .map(|i| self.water.depth(i))
            .fold(0.0, f64::max);
        let away = self.lost + self.water.drained();
        let mut line = format!(
            "EAU VERSEE: {:.0} L   AU SOL: {:.0} L, {:.0} CM AU PLUS",
            1e3 * self.poured,
            1e3 * self.water.volume(),
            100.0 * deepest
        );
        let aloft = self.aloft();
        if aloft > 5e-4 {
            line += &format!("   SUR LES TOITS: {:.0} L", 1e3 * aloft);
        }
        if self.given > 5e-4 {
            line += &format!("   DANS LE BASSIN: {:.0} L", 1e3 * self.given);
        }
        if away > 5e-4 {
            line += &format!("   PARTIE: {:.0} L", 1e3 * away);
        }
        vec![line]
    }

    /// Le jet et la surface de la nappe.
    pub fn drawn(&self) -> (Vec<Drawn>, Option<Arc<[Vertex]>>) {
        let look = |position, mesh, scale, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh,
                scale,
                color: if self.liquid.water {
                    [0.10, 0.38, 0.62]
                } else {
                    [0.72, 0.52, 0.12]
                },
                opacity,
                material: None,
            },
        };
        // Un jet se mêle d'air : il est blanc et opaque. Des grains entre deux gouttes le
        // montrent continu.
        let between = if self.drops.len() < DROPS / 3 { 3 } else { 1 };
        let gap = BETWEEN as f64 * TIME_STEP / f64::from(between);
        let mut drawn: Vec<Drawn> = (self.drops.iter())
            .flat_map(|drop| {
                let usual = RATE * BETWEEN as f64 * TIME_STEP;
                let radius = DROP * (drop.volume / usual).cbrt();
                let count = if drop.v.length() > 2.0 { between } else { 1 };
                (0..count).map(move |k| {
                    let x = drop.x + f64::from(k) * gap * drop.v;
                    let mut grain = look(x, Mesh::Sphere, DVec3::splat(radius), 1.0);
                    grain.visual.color = [0.66, 0.82, 0.93];
                    grain
                })
            })
            .collect();
        let mut mesh = surface(&self.water);
        for water in self.roofs.iter().filter_map(|roof| roof.water.as_ref()) {
            mesh.extend(surface(water));
        }
        if mesh.is_empty() {
            return (drawn, None);
        }
        drawn.push(look(
            self.origin,
            Mesh::Fragment(FLOOD_MESH),
            DVec3::ONE,
            0.6,
        ));
        (drawn, Some(mesh.into()))
    }
}

/// Direction où lancer l'eau de `from` pour qu'elle retombe sur `target` ; au plus loin
/// possible si `target` est hors de portée. Un tir sans frottement : la plus tendue des deux
/// paraboles.
pub fn launch(from: DVec3, target: DVec3) -> Option<DVec3> {
    let away = target - from;
    let flat = away.with_z(0.0);
    let (x, z) = (flat.length(), away.z);
    let g = GRAVITY.length();
    let square = SPEED * SPEED;
    if x < 1e-3 {
        return away.try_normalize();
    }
    let reach = square * square - g * (g * x * x + 2.0 * z * square);
    let slope = (square - reach.max(0.0).sqrt()) / (g * x);
    (flat / x + slope * DVec3::Z).try_normalize()
}

impl Roof {
    /// Donne à la nappe le relief du toit.
    fn lay(&mut self) -> Result<(), FluidError> {
        let Some(water) = &mut self.water else {
            return Ok(());
        };
        // L'eau dont le toit s'est dérobé tombe de là où elle était.
        let gone: Vec<usize> = (0..water.len())
            .filter(|i| water.depth(*i) > 0.0 && !self.tops.contains_key(i))
            .collect();
        for i in gone {
            let z = water.bed(i);
            fall(water, &mut self.falling, i, z);
        }
        let bed: Vec<f64> = (0..water.len())
            .map(|i| self.tops.get(&i).map_or(VOID, |top| top.0))
            .collect();
        water.set_bed(&bed)
    }

    fn flow(&mut self) -> Result<(), FluidError> {
        let Some(water) = &mut self.water else {
            return Ok(());
        };
        water.advance(STRIDE as f64 * TIME_STEP)?;
        let [low, high] = water.active();
        for j in low[1]..high[1] {
            for i in low[0]..high[0] {
                let k = i + CELLS * j;
                if water.depth(k) == 0.0 || self.tops.contains_key(&k) {
                    continue;
                }
                // Du bord le plus proche.
                let near = |di: usize, dj: usize| {
                    let (i, j) = ((i + di).checked_sub(1)?, (j + dj).checked_sub(1)?);
                    Some(self.tops.get(&(i + CELLS * j)).filter(|_| i < CELLS)?.0)
                };
                let sides = [(0, 1), (2, 1), (1, 0), (1, 2)];
                let z = (sides.iter().filter_map(|&(i, j)| near(i, j))).fold(0.0, f64::max);
                fall(water, &mut self.falling, k, z);
            }
        }
        Ok(())
    }
}

/// Retire l'eau de la maille `i`, qui tombera de la hauteur `z`.
fn fall(water: &mut Shallow, falling: &mut BTreeMap<usize, (f64, DVec3, f64)>, i: usize, z: f64) {
    let (volume, [u, v]) = water.take(i);
    if volume > 0.0 {
        let sum = falling.entry(i).or_default();
        sum.0 += volume;
        sum.1 += volume * DVec3::new(u, v, 0.0);
        sum.2 = sum.2.max(z);
    }
}

/// Volume d'eau dessiné, fermé, par blocs de mailles d'autant plus gros qu'il y en a.
fn surface(water: &Shallow) -> Vec<Vertex> {
    let levels = |i: usize| [water.bed(i), water.bed(i) + water.depth(i)];
    let [low, high] = water.active();
    let cells = || (low[1]..high[1]).flat_map(|j| (low[0]..high[0]).map(move |i| [i, j]));
    let wet = |at: &[usize; 2]| water.depth(at[0] + CELLS * at[1]) > SEEN;
    let count = cells().filter(wet).count();
    let block = (1..).find(|b| count / (b * b) <= DRAWN).unwrap_or(1);
    let wide = CELLS.div_ceil(block);
    // Somme du sol, du niveau et du nombre des mailles mouillées de chaque bloc.
    let mut blocks = vec![[0.0f64; 3]; wide * wide];
    for [i, j] in cells().filter(wet) {
        let [bed, level] = levels(i + CELLS * j);
        let sums = &mut blocks[i / block + wide * (j / block)];
        for (sum, value) in sums.iter_mut().zip([bed, level, 1.0]) {
            *sum += value;
        }
    }
    let at = |i: isize, j: isize| {
        let inside = i >= 0 && j >= 0 && (i as usize) < wide && (j as usize) < wide;
        inside
            .then(|| blocks[i as usize + wide * j as usize])
            .filter(|sums| sums[2] > 0.0)
    };
    let size = block as f64 * SIDE;
    // Bas et haut d'un coin : moyenne des blocs mouillés qui le touchent.
    let corner = |i: isize, j: isize| {
        let mut sums = [0.0; 3];
        for (di, dj) in [(-1, -1), (0, -1), (-1, 0), (0, 0)] {
            if let Some(block) = at(i + di, j + dj) {
                (0..3).for_each(|k| sums[k] += block[k] / block[2]);
            }
        }
        let place = |z: f64| DVec3::new(i as f64 * size, j as f64 * size, z);
        // Juste au-dessus du sol, pour ne pas se confondre avec lui.
        [place(sums[0] / sums[2] + 3e-4), place(sums[1] / sums[2])]
    };
    let mut out = Vec::new();
    let mut quad = |corners: [DVec3; 4]| {
        for t in [[0, 1, 2], [0, 2, 3]] {
            let [a, b, c] = t.map(|k| corners[k]);
            let n = (b - a).cross(c - a).normalize_or_zero();
            out.extend([a, b, c].map(|x| [x.x, x.y, x.z, n.x, n.y, n.z].map(|v| v as f32)));
        }
    };
    for (k, _) in blocks.iter().enumerate().filter(|(_, b)| b[2] > 0.0) {
        let (i, j) = ((k % wide) as isize, (k / wide) as isize);
        let around = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(di, dj)| corner(i + di, j + dj));
        let [bottom, top] = [0, 1].map(|k| around.map(|c| c[k]));
        quad(top);
        quad([bottom[3], bottom[2], bottom[1], bottom[0]]);
        for (side, (di, dj)) in [(0, -1), (1, 0), (0, 1), (-1, 0)].into_iter().enumerate() {
            if at(i + di, j + dj).is_none() {
                let next = (side + 1) % 4;
                quad([bottom[side], bottom[next], top[next], top[side]]);
            }
        }
    }
    out
}
