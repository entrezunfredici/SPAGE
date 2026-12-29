//! Des montages électriques faits de pièces ordinaires : une bobine et son interrupteur, un tube
//! de cuivre où tombe un aimant, une roue que son courant fait tourner.

use engine_core::DVec3;

use super::{BRONZE, FLAT, Gadget, Hold, Kit, PINE, STEEL};
use crate::build::Form;

const COPPER: &str = "CUIVRE";
const MAGNET: &str = "AIMANT NEODYME";
const BATTERY: &str = "BATTERIE";

/// Une bobine de six tours sur un noyau d'acier, une batterie et une barre posée qui ferme le
/// circuit ; un anneau fermé sur le même noyau. Rend la barre, une pièce de l'anneau et le noyau.
pub fn coil() -> (Gadget, [usize; 3]) {
    use Hold::{Free, Ground, To};
    const TURNS: usize = 6;
    /// Pas, épaisseur du fil, demi-côté d'un tour, hauteur de l'axe.
    const PITCH: f64 = 0.03;
    const WIRE: f64 = 0.015;
    const HALF: f64 = 0.04;
    const AXIS: f64 = 0.05 + HALF + 0.5 * WIRE;
    const FIRST: f64 = -0.075;
    /// Bout des fils, du côté de la batterie, et face de ses bornes.
    const LEAD: f64 = -0.30;
    const POLE: f64 = 0.125 + 0.5 * WIRE;
    let mut kit = Kit::default();
    kit.block(PINE, [0.03, 0.0, 0.025], [0.42, 0.13, 0.05], Ground);
    let core = kit.block(STEEL, [0.045, 0.0, AXIS], [0.35, 0.04, 0.04], Free);
    let high = AXIS - 0.02 - 0.05;
    for x in [-0.12, 0.21] {
        kit.block(
            PINE,
            [x, 0.0, 0.05 + 0.5 * high],
            [0.02, 0.06, high],
            To(&[core]),
        );
    }
    let outer = HALF + 0.5 * WIRE;
    let mut last = None;
    let mut ends = [0; 2];
    for turn in 0..TURNS {
        let x = FIRST + PITCH * turn as f64;
        // Le premier fil du bas et le dernier du haut vont jusqu'à la batterie.
        let far = |goes: bool, to: f64| if goes { to } else { -HALF };
        let bottom = far(turn == 0, LEAD);
        let hold: Vec<usize> = last.into_iter().collect();
        let low = kit.block(
            COPPER,
            [x, 0.5 * (HALF + bottom), AXIS - HALF],
            [WIRE, HALF - bottom, WIRE],
            To(&hold),
        );
        let side = [WIRE, WIRE, 2.0 * HALF + WIRE];
        let right = kit.block(COPPER, [x, outer, AXIS], side, To(&[low]));
        let top = far(turn + 1 == TURNS, -0.20);
        let up = kit.block(
            COPPER,
            [x, 0.5 * (HALF + top), AXIS + HALF],
            [WIRE, HALF - top, WIRE],
            To(&[right]),
        );
        if turn == 0 {
            ends[0] = low;
        }
        if turn + 1 < TURNS {
            // Le côté incliné, contre les bouts, passe au tour suivant.
            let long = PITCH.hypot(2.0 * HALF) + WIRE;
            let lean = DVec3::new(0.0, -(PITCH / (2.0 * HALF)).atan(), 0.0);
            let center = [x + 0.5 * PITCH, -outer, AXIS];
            let size = [WIRE, WIRE, long];
            last = Some(kit.fit((Form::Block, COPPER, center, size, lean), To(&[up])));
        }
        ends[1] = up;
    }
    // Du premier fil à une borne.
    let across = LEAD - 0.5 * WIRE;
    let back = LEAD - WIRE - 0.075;
    let low = AXIS - HALF;
    let x = 0.5 * (FIRST + 0.5 * WIRE - POLE - 0.5 * WIRE);
    let wide = FIRST + 0.5 * WIRE + POLE + 0.5 * WIRE;
    let cross = kit.block(COPPER, [x, across, low], [wide, WIRE, WIRE], To(&[ends[0]]));
    let tall = low + 0.5 * WIRE;
    let post = [-POLE, back, 0.5 * tall];
    kit.block(COPPER, post, [WIRE, 0.15, tall], To(&[cross]));
    // De l'autre borne à l'interrupteur, une barre posée sur deux fils.
    let end = FIRST + PITCH * (TURNS - 1) as f64;
    let top = AXIS + HALF;
    let next = kit.block(COPPER, [end, -0.27, top], [WIRE, 0.06, WIRE], Free);
    let x = 0.5 * (end - 0.5 * WIRE + POLE + 0.5 * WIRE);
    let wide = POLE + WIRE - end;
    let cross = kit.block(COPPER, [x, across, top], [wide, WIRE, WIRE], To(&[next]));
    let tall = top + 0.5 * WIRE;
    let post = [POLE, back, 0.5 * tall];
    kit.block(COPPER, post, [WIRE, 0.15, tall], To(&[cross]));
    kit.block(BATTERY, [0.0, -0.40, 0.1], [0.25, 0.17, 0.20], Free);
    let bar = [end, -0.22, top + WIRE];
    let switch = kit.block(COPPER, bar, [0.03, 0.10, WIRE], Free);
    // L'anneau, au bout du noyau.
    let x = 0.15;
    let low = kit.block(
        COPPER,
        [x, 0.0, AXIS - HALF],
        [0.03, 2.0 * HALF, WIRE],
        Free,
    );
    let side = [0.03, WIRE, 2.0 * HALF + WIRE];
    let sides = [-outer, outer].map(|y| kit.block(COPPER, [x, y, AXIS], side, To(&[low])));
    let size = [0.03, 2.0 * HALF, WIRE];
    kit.block(COPPER, [x, 0.0, AXIS + HALF], size, To(&sides));
    (kit.done("BOBINE", true), [switch, low, core])
}

/// Un aimant au-dessus d'un tube carré de cuivre, sur une latte qu'il suffit de retirer ; rend la
/// latte et l'aimant.
pub fn tube() -> (Gadget, [usize; 2]) {
    const INNER: f64 = 0.05;
    const WALL: f64 = 0.01;
    const HIGH: f64 = 0.6;
    let mut kit = Kit::default();
    let out = 0.5 * (INNER + WALL);
    let mut sides = Vec::new();
    for x in [-out, out] {
        sides.push(kit.block(
            COPPER,
            [x, 0.0, 0.5 * HIGH],
            [WALL, INNER, HIGH],
            Hold::Ground,
        ));
    }
    for y in [-out, out] {
        let size = [INNER + 2.0 * WALL, WALL, HIGH];
        kit.block(COPPER, [0.0, y, 0.5 * HIGH], size, Hold::To(&sides));
    }
    let slat = [0.0, 0.0, HIGH + 0.005];
    let slat = kit.block(PINE, slat, [0.02, 0.12, 0.01], Hold::Free);
    let magnet = kit.block(
        MAGNET,
        [0.0, 0.0, HIGH + 0.02],
        [0.04, 0.04, 0.02],
        Hold::Free,
    );
    (kit.done("TUBE DE CUIVRE", true), [slat, magnet])
}

/// La roue de Faraday : un disque de cuivre à plat au-dessus d'un aimant rond. Le courant va de l'axe
/// au bord, et l'aimant le pousse de côté. Le poids des pièces tient tous les contacts. Rend le
/// disque.
pub fn wheel() -> (Gadget, usize) {
    faraday(false)
}

/// La même roue ; `rides` : l'aimant est fixé sous le disque et tourne avec lui.
pub(crate) fn faraday(rides: bool) -> (Gadget, usize) {
    use Hold::{Free, Ground, To};
    /// Dessus du palier et du disque, et rayon du disque.
    const BEARING: f64 = 0.17;
    const TOP: f64 = 0.225;
    const RADIUS: f64 = 0.12;
    const THICK: f64 = 0.01;
    let mut kit = Kit::default();
    // L'axe tourne sur une plaque de bronze huilé, dans un palier que portent deux poteaux. Sur du
    // cuivre nu, le frottement mangerait plus de la moitié du couple.
    let plate = kit.block(BRONZE, [0.0, 0.0, 0.02], [0.12, 0.12, 0.04], Ground);
    let posts =
        [-0.085, 0.085].map(|x| kit.block(PINE, [x, 0.0, 0.035], [0.04, 0.12, 0.07], Ground));
    let bearing = [0.0, 0.0, 0.5 * (0.07 + BEARING)];
    let bearing = kit.block(BRONZE, bearing, [0.21, 0.08, BEARING - 0.07], To(&posts));
    kit.ream(bearing, [0.0, 0.0, 0.12], [0.0305, 0.2], true);
    let size = [2.0 * RADIUS, 2.0 * RADIUS, THICK];
    let disc = [0.0, 0.0, TOP - 0.5 * THICK];
    let disc = kit.fit((Form::Cylinder, COPPER, disc, size, FLAT), Free);
    let (height, hold) = if rides {
        (TOP - THICK - 0.015, disc)
    } else {
        (BEARING + 0.015, bearing)
    };
    let magnet = [0.0, 0.0, height];
    let size = [0.2, 0.2, 0.03];
    let magnet = kit.fit((Form::Cylinder, MAGNET, magnet, size, FLAT), To(&[hold]));
    kit.ream(magnet, [0.0, 0.0, height], [0.05, 0.1], true);
    let long = TOP - THICK - 0.04;
    let axle = [0.0, 0.0, 0.04 + 0.5 * long];
    let size = [0.03, 0.03, long];
    kit.fit((Form::Cylinder, COPPER, axle, size, FLAT), To(&[disc]));
    // Un repère, pour voir tourner.
    let mark = [0.0, 0.0, TOP + 0.0025];
    kit.block("ALUMINIUM", mark, [0.15, 0.03, 0.005], To(&[disc]));
    // Le balai : une barre posée sur le bord du disque et sur une colonne, entre des butées.
    let foot = kit.block(COPPER, [0.2685, -0.05, 0.02], [0.067, 0.14, 0.04], Ground);
    let column = [0.27, 0.0, 0.5 * TOP + 0.02];
    kit.block(COPPER, column, [0.03, 0.04, TOP - 0.04], To(&[foot]));
    for y in [-0.061, 0.061] {
        kit.block(PINE, [0.155, y, 0.135], [0.05, 0.1, 0.27], Ground);
    }
    kit.block(PINE, [0.323, -0.0325, 0.135], [0.04, 0.095, 0.27], Ground);
    let brush = [0.1935, 0.0, TOP + 0.0075];
    let brush = kit.block(COPPER, brush, [0.217, 0.02, 0.015], Free);
    // Son talon, derrière la colonne : le courant le tire vers l'axe.
    kit.block(
        COPPER,
        [0.294, 0.0, TOP - 0.0075],
        [0.016, 0.02, 0.015],
        To(&[brush]),
    );
    // La batterie entre la colonne et le retour, qui passe sous l'axe.
    kit.block(BATTERY, [0.27, 0.145, 0.1], [0.17, 0.25, 0.20], Free);
    let out = kit.block(COPPER, [0.135, 0.28, 0.02], [0.33, 0.02, 0.04], Ground);
    kit.block(
        COPPER,
        [0.0, 0.165, 0.02],
        [0.04, 0.21, 0.04],
        To(&[out, plate]),
    );
    (kit.done("ROUE DE FARADAY", true), disc)
}
