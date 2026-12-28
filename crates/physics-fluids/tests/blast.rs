//! Chocs et explosions comparés à des solutions exactes et à une loi publiée. Tolérances :
//! `.agents/validation/reference-cases.md`.

use engine_core::{Capsule, Cuboid, Cylinder, DQuat, DVec3};
use physics_fluids::{Blast, Edge, Panels};

const AIR: f64 = 1.4;
const CLOSED: [[Edge; 2]; 3] = [[Edge::Wall; 2]; 3];

/// Pression et vitesse entre les deux ondes d'un tube à choc de gaz au repos (Newton sur
/// la relation exacte).
fn middle(left: [f64; 2], right: [f64; 2]) -> (f64, f64) {
    let g = AIR;
    let side = |p: f64, [density, pressure]: [f64; 2]| {
        let sound = (g * pressure / density).sqrt();
        if p > pressure {
            let a = 2.0 / ((g + 1.0) * density);
            (p - pressure) * (a / (p + (g - 1.0) / (g + 1.0) * pressure)).sqrt()
        } else {
            2.0 * sound / (g - 1.0) * ((p / pressure).powf((g - 1.0) / (2.0 * g)) - 1.0)
        }
    };
    let (mut low, mut high) = (1e-9, 10.0 * left[1].max(right[1]));
    for _ in 0..200 {
        let p = 0.5 * (low + high);
        if side(p, left) + side(p, right) > 0.0 {
            high = p;
        } else {
            low = p;
        }
    }
    (low, 0.5 * (side(low, right) - side(low, left)))
}

/// Tube de Sod (1978) : masse volumique exacte à la vitesse `x / t`, gaz de gauche dilaté,
/// gaz de droite comprimé par un choc.
fn sod(speed: f64) -> f64 {
    let g = AIR;
    let (left, right) = ([1.0, 1.0], [0.125, 0.1]);
    let (p, u) = middle(left, right);
    let c = g.sqrt();
    let behind = (p / left[1]).powf(1.0 / g);
    let slow = u - (g * p / behind).sqrt();
    let ratio = p / right[1];
    let k = (g - 1.0) / (g + 1.0);
    let shocked = right[0] * (ratio + k) / (k * ratio + 1.0);
    let shock = shocked * u / (shocked - right[0]);
    if speed < -c {
        left[0]
    } else if speed < slow {
        let sound = 2.0 / (g + 1.0) * (c - 0.5 * (g - 1.0) * speed);
        (sound / c).powf(2.0 / (g - 1.0))
    } else if speed < u {
        behind
    } else if speed < shock {
        shocked
    } else {
        right[0]
    }
}

fn tube(n: usize, axis: usize) -> (Blast, f64) {
    let mut cells = [1; 3];
    cells[axis] = n;
    let mut blast = Blast::new(cells, 1.0 / n as f64, [[Edge::Open; 2]; 3], 1.0, 1.0, AIR).unwrap();
    blast
        .fill(|x| {
            if x[axis] < 0.5 {
                (1.0, DVec3::ZERO, 1.0)
            } else {
                (0.125, DVec3::ZERO, 0.1)
            }
        })
        .unwrap();
    blast.advance(0.2).unwrap();
    let gap = (0..n)
        .map(|i| (blast.density(i) - sod((blast.cell_center(i)[axis] - 0.5) / 0.2)).abs())
        .sum::<f64>()
        / n as f64;
    (blast, gap)
}

#[test]
fn a_shock_tube_follows_the_exact_solution() {
    // Pression du milieu donnée dans tous les traités : 0,30313.
    assert!((middle([1.0, 1.0], [0.125, 0.1]).0 - 0.30313).abs() < 1e-5);
    let (coarse, fine) = (tube(100, 0).1, tube(400, 0).1);
    println!("écart moyen : {coarse:.5} puis {fine:.5}");
    assert!(coarse < 0.012 && fine < 0.004);
    // Les trois axes se valent.
    for axis in [1, 2] {
        assert!((tube(100, axis).1 - coarse).abs() < 1e-12);
    }
}

/// Un choc droit contre une paroi : pression réfléchie exacte de Rankine et Hugoniot. Même
/// chose contre un solide posé dans la grille.
#[test]
fn a_shock_reflects_on_a_wall_and_on_a_solid() {
    let (rest, density) = (1e5, 1.2);
    let ratio = 6.0;
    let k = (AIR - 1.0) / (AIR + 1.0);
    let shocked = density * (ratio + k) / (k * ratio + 1.0);
    let speed = ((ratio - 1.0) * rest * (1.0 / density - 1.0 / shocked)).sqrt();
    let reflected = ratio * rest * ((3.0 * AIR - 1.0) * ratio - (AIR - 1.0))
        / ((AIR - 1.0) * ratio + AIR + 1.0);
    for solid in [false, true] {
        let edges = [[Edge::Open, Edge::Wall]; 3];
        let mut blast = Blast::new([400, 1, 1], 0.005, edges, density, rest, AIR).unwrap();
        blast
            .fill(|x| {
                if x.x < 0.75 {
                    (shocked, DVec3::X * speed, ratio * rest)
                } else {
                    (density, DVec3::ZERO, rest)
                }
            })
            .unwrap();
        let wall = if solid { 1.5 } else { 2.0 };
        if solid {
            blast.set_solid(|x| x.x > 1.5);
        }
        let front = (ratio - 1.0) * rest / (density * speed);
        blast.advance((wall - 0.75) / front + 3e-4).unwrap();
        let near = blast
            .cell_at(DVec3::new(wall - 0.05, 0.001, 0.001))
            .unwrap();
        let got = blast.pressure(near);
        println!("réfléchie : {got:.0} Pa pour {reflected:.0}");
        assert!((got / reflected - 1.0).abs() < 0.01);
    }
}

/// Explosion forte de Sedov et Taylor : rayon `1,033 (E t² / ρ)^(1/5)`, dans un huitième
/// d'espace.
#[test]
fn a_strong_explosion_grows_as_sedov_found() {
    let n = 40;
    let mut blast = Blast::new([n; 3], 1.0 / n as f64, CLOSED, 1.0, 1e-5, AIR).unwrap();
    blast.release(DVec3::ZERO, 0.08, 1.0 / 8.0).unwrap();
    let [mass, energy] = blast.totals();
    blast.advance(0.6).unwrap();
    let [mass_after, energy_after] = blast.totals();
    assert!((mass_after / mass - 1.0).abs() < 1e-12);
    assert!((energy_after / energy - 1.0).abs() < 1e-12);
    let exact = 1.033 * 0.6f64.powf(0.4);
    // Le front : là où la masse volumique est la plus forte, sur un axe et en diagonale.
    let front = |direction: DVec3| {
        let samples = (0..2000).map(|k| f64::from(k) / 2000.0);
        let dense = |r: f64| {
            blast
                .cell_at(r * direction + DVec3::splat(1e-6))
                .map_or(0.0, |i| blast.density(i))
        };
        samples
            .max_by(|a, b| dense(*a).total_cmp(&dense(*b)))
            .unwrap()
    };
    let radii = [front(DVec3::X), front(DVec3::ONE.normalize())];
    println!("fronts {radii:?} pour {exact}");
    for r in radii {
        assert!((r / exact - 1.0).abs() < 0.04, "{r}");
    }
}

/// Surpression maximale à distance d'une explosion dans l'air, contre la loi (21) de Díaz et
/// Rigby (2022), proche de celle de Brode : `7 E / (6 · 7,86 R³)`, tant qu'elle dépasse
/// quelques atmosphères.
#[test]
fn an_explosion_in_air_pushes_as_published() {
    // Un huitième de 1 kg de TNT (4,3 MJ/kg).
    let (energy, n, side) = (4.3e6, 40, 0.03);
    let edges = [[Edge::Wall, Edge::Open]; 3];
    let mut blast = Blast::new([n; 3], side, edges, 1.225, 101_325.0, AIR).unwrap();
    blast.release(DVec3::ZERO, 0.1, energy / 8.0).unwrap();
    // Plus près, la grille émousse le pic : 27 % de moins à 0,7 m, 17 % sur une grille 1,6
    // fois plus fine.
    let places = [0.9, 1.0, 1.1];
    let mut peaks = [0.0f64; 3];
    for _ in 0..80 {
        blast.advance(1.5e-5).unwrap();
        for (peak, r) in peaks.iter_mut().zip(places) {
            let i = blast.cell_at(DVec3::ONE.normalize() * r).unwrap();
            *peak = peak.max(blast.pressure(i) - 101_325.0);
        }
    }
    for (peak, r) in peaks.iter().zip(places) {
        let law = 7.0 * energy / (6.0 * 7.86 * r * r * r);
        println!("{r} m : {:.0} kPa pour {:.0} kPa", peak / 1e3, law / 1e3);
        assert!((peak / law - 1.0).abs() < 0.2, "{r} m");
    }
}

#[test]
fn a_quiet_gas_stays_quiet_and_bad_inputs_are_refused() {
    let mut blast = Blast::new([8; 3], 0.1, CLOSED, 1.2, 1e5, AIR).unwrap();
    assert_eq!(blast.advance(1.0).unwrap(), 0);
    assert_eq!(blast.greatest_overpressure(), 0.0);
    blast.set_solid(|_| true);
    assert!(blast.release(DVec3::splat(0.4), 0.2, 1.0).is_err());
    assert!(Blast::new([0, 1, 1], 0.1, CLOSED, 1.2, 1e5, AIR).is_err());
    assert!(Blast::new([4; 3], 0.1, CLOSED, 1.2, 1e5, 1.0).is_err());
}

/// Une surface fermée ne reçoit rien d'une pression uniforme, et le même pavé donne la même
/// poussée par ses dimensions ou par ses sommets.
#[test]
fn the_panels_of_a_body_close_its_surface() {
    let half = DVec3::new(0.3, 0.2, 0.1);
    let corners: Vec<DVec3> = (0..8)
        .map(|k| half * DVec3::from_array([1, 2, 4].map(|b| if k & b == 0 { -1.0 } else { 1.0 })))
        .collect();
    let shapes: [Panels; 4] = [
        Panels::new(&Cuboid::new(half).unwrap()).unwrap(),
        Panels::convex(&corners),
        Panels::new(&Capsule::new(0.2, 0.1).unwrap()).unwrap(),
        Panels::new(&Cylinder::new(0.2, 0.1).unwrap()).unwrap(),
    ];
    let mut blast = Blast::new([20; 3], 0.1, CLOSED, 1.2, 1e5, AIR).unwrap();
    let place = DVec3::splat(1.0);
    let turn = DQuat::from_rotation_z(0.4);
    // La pression croît de 1000 Pa par mètre : la poussée vaut celle d'Archimède.
    blast
        .fill(|x| (1.2, DVec3::ZERO, 1e5 + 1e3 * (x.x - 1.0)))
        .unwrap();
    for (rank, panels) in shapes.iter().enumerate() {
        let uniform = panels.forces(&[7.0; 200], place, turn);
        let sum: DVec3 = uniform.iter().map(|(_, f)| *f).sum();
        let size: f64 = uniform.iter().map(|(_, f)| f.length()).sum();
        assert!(sum.length() < 0.03 * size, "{rank} : {sum}");
        let over = blast.overpressures(panels, place, turn);
        let push: DVec3 = (panels.forces(&over, place, turn).iter())
            .map(|(_, f)| *f)
            .sum();
        println!("{rank} : {push}");
        if rank < 2 {
            let exact = -1e3 * 8.0 * half.element_product();
            assert!((push.x / exact - 1.0).abs() < 0.3, "{rank} : {push}");
        }
        assert!(panels.covers(DVec3::ZERO) && !panels.covers(DVec3::splat(0.25)));
    }
}
