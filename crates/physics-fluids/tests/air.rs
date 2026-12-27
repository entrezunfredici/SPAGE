//! Gaz dilatable et corps dans l'air, comparés à des solutions exactes, à des calculs de
//! référence et à des mesures. Tolérances :
//! `.agents/validation/reference-cases.md`, « Grands écarts et corps dans l'air ».

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use engine_core::{Compute, Cuboid, Cylinder, DQuat, DVec3, Sphere};
use physics_fluids::{Body, Boundary, Flow, Fluid, FluidError, Grid, Heat, ThermalWall};

const STILL: Boundary = Boundary::STILL;
const LOOP: Boundary = Boundary::Periodic;

/// Air à 1 atm et 20 °C : r, c_p et pression.
const GAS: [f64; 3] = [287.0, 1004.5, 101_325.0];

fn still(_: DVec3) -> DVec3 {
    DVec3::ZERO
}

fn held(body: Body) -> Body {
    body.holding([true; 3]).without_spin()
}

// ---- Gaz dilatable ----

/// Boîte fermée de gaz, chauffée par sa source, avec un corps ou non.
fn heated_box(ball: bool) -> Flow {
    let [r, capacity, pressure] = GAS;
    let grid = Grid::new([12; 3], [0.05; 3], [STILL; 3]).unwrap();
    let density = pressure / (r * 300.0);
    let heat = Heat::new(0.03, capacity, 0.0, 300.0).unwrap();
    let heat = heat.as_gas(pressure).unwrap().with_sutherland(110.5);
    let mut flow = Flow::new(
        grid,
        Fluid::new(density, 2e-3).unwrap(),
        DVec3::NEG_Z * 9.81,
        still,
    )
    .unwrap()
    .with_heat(heat.unwrap(), |x| 300.0 + 200.0 * x.x)
    .unwrap();
    let power: Vec<f64> = (0..grid.len())
        .map(|i| {
            if grid.cell_center(i).z < 0.1 {
                5e4
            } else {
                0.0
            }
        })
        .collect();
    flow.set_heat_source(&power).unwrap();
    if ball {
        let ball = Sphere::new(0.12).unwrap();
        let body = Body::new(&ball, 1.0, DVec3::new(0.3, 0.29, 0.37)).unwrap();
        let body = body.with_heat(20.0, 300.0).unwrap();
        flow.add_body(held(body)).unwrap();
    }
    flow
}

#[test]
fn a_heated_box_keeps_its_gas_and_gains_the_heat_given() {
    let mut flow = heated_box(false);
    let mass = |f: &Flow| f.density().iter().sum::<f64>();
    let (start, pressure) = (mass(&flow), flow.gas_pressure().unwrap());
    // Seul le premier pas perd un peu de masse : au repos, l'air ne se dilate pas encore.
    flow.advance(1e-3).unwrap();
    let settled = mass(&flow);
    assert!((settled / start - 1.0).abs() < 1e-7);
    flow.advance(0.199).unwrap();
    assert!((mass(&flow) / settled - 1.0).abs() < 1e-11);
    // Énergie interne `P V / (γ − 1)`.
    let [r, capacity, _] = GAS;
    let volume = 0.6f64.powi(3);
    let given = 5e4 * (0.1 / 0.6) * volume * 0.2;
    let stored = (flow.gas_pressure().unwrap() - pressure) * volume * (capacity / r - 1.0);
    assert!((stored / given - 1.0).abs() < 1e-9, "{stored} J, {given} J");
    let hottest = flow
        .temperature()
        .unwrap()
        .iter()
        .fold(0.0, |m: f64, t| m.max(*t));
    assert!(
        hottest > 380.0 && flow.max_divergence() < 1e-8,
        "{hottest} K"
    );
}

#[test]
fn a_body_takes_the_heat_the_gas_loses() {
    let mut flow = heated_box(true);
    let before = flow.gas_pressure().unwrap();
    flow.advance(0.2).unwrap();
    let body = &flow.bodies()[0];
    let taken = body.heat_received();
    assert!((taken / (20.0 * (body.temperature - 300.0)) - 1.0).abs() < 1e-9);
    // Une maille compte pour du gaz si son centre est hors du corps.
    let grid = *flow.grid();
    let free = |i: usize| (grid.cell_center(i) - body.position).length() > 0.12;
    let cells = (0..grid.len()).filter(|&i| free(i)).count() as f64;
    let [r, capacity, _] = GAS;
    let rise = flow.gas_pressure().unwrap() - before;
    let stored = rise * cells * grid.cell_volume() * (capacity / r - 1.0);
    let given = 5e4 * (0.1 / 0.6) * 0.6f64.powi(3) * 0.2;
    println!("reçu par la boule {taken:.3} J, par le gaz {stored:.2} J, donné {given:.2} J");
    assert!(taken > 0.5 && ((stored + taken) / given - 1.0).abs() < 1e-3);
}

/// Cavité de Le Quéré et al. (2005), `ε = 0,6`, `T₀ = 600 K` : Nusselt chaud et froid, et
/// pression rapportée à celle de départ.
fn hot_cavity(cells: usize, rayleigh: f64, sutherland: bool) -> [f64; 3] {
    let (reference, g, prandtl, side) = (600.0, 9.81, 0.71, 0.1f64);
    let [r, capacity, pressure] = GAS;
    let density = pressure / (r * reference);
    // Ra = Pr g ρ₀² ΔT L³ / (T₀ μ₀²), avec ΔT = 1,2 T₀.
    let mu = (prandtl * g * density * density * 1.2 * side.powi(3) / rayleigh).sqrt();
    let k = mu * capacity / prandtl;
    let (hot, cold) = (960.0, 240.0);
    let h = side / cells as f64;
    let grid = Grid::new([cells, 1, cells], [h; 3], [STILL, LOOP, STILL]).unwrap();
    let mut heat = (Heat::new(k, capacity, 0.0, reference).unwrap())
        .as_gas(pressure)
        .unwrap()
        .with_walls(
            0,
            ThermalWall::Temperature(hot),
            ThermalWall::Temperature(cold),
        )
        .unwrap();
    if sutherland {
        heat = heat.with_sutherland(110.5).unwrap();
    }
    let fluid = Fluid::new(density, mu).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::NEG_Z * g, still)
        .unwrap()
        .with_heat(heat, |_| reference)
        .unwrap()
        .with_compute(Compute::serial())
        .with_volume_error(1e-8)
        .unwrap();
    let unit = k * (hot - cold) * h;
    let mut last = [0.0; 3];
    for _ in 0..200 {
        flow.advance(2.0 * side / (g * 1.2 * side).sqrt()).unwrap();
        let [left, right] = flow.wall_heat(0);
        let now = [
            left / unit,
            -right / unit,
            flow.gas_pressure().unwrap() / pressure,
        ];
        let change = (0..3).fold(0.0f64, |m, k| m.max((now[k] - last[k]).abs()));
        last = now;
        if change < 3e-4 {
            break;
        }
    }
    println!("{cells} mailles : {last:.5?} à {:.1} s", flow.time());
    last
}

fn assert_like(found: [f64; 3], nusselt: f64, pressure: f64, most: [f64; 2]) {
    assert!((found[0] / found[1] - 1.0).abs() < 1e-3);
    assert!((found[0] / nusselt - 1.0).abs() < most[0], "{found:?}");
    assert!((found[2] / pressure - 1.0).abs() < most[1], "{found:?}");
}

#[test]
fn a_very_hot_cavity_passes_on_all_the_heat_it_gets() {
    // Trop grossier pour la référence : seul le bilan est exigé.
    let [hot, cold, pressure] = hot_cavity(16, 1e4, true);
    assert!((hot / cold - 1.0).abs() < 2e-3 && hot > 1.5);
    assert!(pressure > 0.8 && pressure < 1.0);
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn a_very_hot_cavity_of_constant_properties_matches_le_quere() {
    assert_like(hot_cavity(48, 1e6, false), 8.85978, 0.856338, [0.06, 0.015]);
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn a_very_hot_cavity_of_real_air_matches_le_quere() {
    assert_like(hot_cavity(48, 1e6, true), 8.6866, 0.924487, [0.05, 0.005]);
}

// ---- Corps ----

/// Poiseuille entre une paroi et une dalle posée au milieu de mailles : plus grand écart,
/// rapporté à la plus grande vitesse.
fn slab_error(cells: usize) -> f64 {
    let (h, gap) = (1.0 / cells as f64, 0.63);
    let grid = Grid::new([4, 1, cells], [h; 3], [LOOP, LOOP, STILL]).unwrap();
    let mut flow = Flow::new(grid, Fluid::new(1.0, 1.0).unwrap(), DVec3::X, still)
        .unwrap()
        .with_compute(Compute::serial());
    let slab = Cuboid::new(DVec3::new(4.0, 4.0, 0.1)).unwrap();
    let at = DVec3::new(2.0 * h, 0.5 * h, gap + 0.1);
    flow.add_body(held(Body::new(&slab, 1.0, at).unwrap()))
        .unwrap();
    flow.advance(0.8).unwrap();
    (0..grid.len())
        .map(|i| (grid.face_center(0, i).z, flow.velocity(0)[i]))
        .filter(|(z, _)| *z < gap)
        .map(|(z, u)| (u - 0.5 * z * (gap - z)).abs())
        .fold(0.0, f64::max)
        / (gap * gap / 8.0)
}

#[test]
fn air_sticks_to_a_body_that_cuts_the_cells_at_order_two() {
    let errors = [8, 16, 32].map(slab_error);
    println!("dalle : {errors:?}");
    assert!(errors[2] < 3e-3);
    assert!(errors[0] / errors[1] > 3.5 && errors[1] / errors[2] > 3.5);
}

/// Réseau cubique de boules de rayon 0,2 en écoulement de Stokes : traînée rapportée à
/// celle d'une boule seule, d'après la vitesse moyenne dans toute la boîte.
fn array_drag(cells: usize) -> f64 {
    let (h, radius, push) = (1.0 / cells as f64, 0.2, 1e-3);
    let grid = Grid::new([cells; 3], [h; 3], [LOOP; 3]).unwrap();
    let mut flow = Flow::new(grid, Fluid::new(1.0, 1.0).unwrap(), DVec3::X * push, still)
        .unwrap()
        .with_volume_error(1e-9)
        .unwrap();
    let ball = Sphere::new(radius).unwrap();
    // Pas centrée sur une maille.
    let at = DVec3::splat(0.5) + DVec3::new(0.3, 0.17, 0.41) * h;
    flow.add_body(held(Body::new(&ball, 1.0, at).unwrap()))
        .unwrap();
    flow.advance(1.0).unwrap();
    let k = push / (6.0 * PI * radius * flow.mean_velocity().x);
    println!("réseau : {cells} mailles, K = {k:.4}");
    k
}

#[test]
fn slow_flow_through_an_array_of_balls_drags_as_hasimoto_says() {
    let a: f64 = 0.2;
    let exact = 1.0 / (1.0 - 2.837 * a + 4.19 * a.powi(3) - 27.4 * a.powi(6));
    println!("attendu {exact:.4}");
    assert!((array_drag(12) / exact - 1.0).abs() < 0.10);
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn slow_flow_through_an_array_of_balls_converges_to_hasimoto() {
    let a: f64 = 0.2;
    let exact = 1.0 / (1.0 - 2.837 * a + 4.19 * a.powi(3) - 27.4 * a.powi(6));
    let [coarse, fine] = [12, 24].map(|n| (array_drag(n) / exact - 1.0).abs());
    assert!(fine < 0.03 && fine < 0.6 * coarse, "{coarse} {fine}");
}

/// Accélération au départ d'une boule cinq fois plus légère que le fluide : la poussée
/// d'Archimède porte aussi la moitié de son volume de fluide.
fn balloon(cells: usize) -> f64 {
    let grid = Grid::new([cells; 3], [1.6 / cells as f64; 3], [STILL; 3]).unwrap();
    let fluid = Fluid::new(1.0, 1e-4).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::NEG_Z, still).unwrap();
    let ball = Sphere::new(0.2).unwrap();
    let mass = 0.2 * 4.0 / 3.0 * PI * 0.008;
    let body = Body::new(&ball, mass, DVec3::splat(0.8)).unwrap();
    flow.add_body(body).unwrap();
    flow.advance(0.02).unwrap();
    flow.bodies()[0].velocity.z / 0.02
}

#[test]
fn a_balloon_takes_off_with_half_its_volume_of_air() {
    let exact = (1.0 - 0.2) / (0.2 + 0.5);
    let found = [16, 24].map(balloon);
    println!("ballon : {found:.4?} au lieu de {exact:.4}");
    assert!(found.iter().all(|a| (a / exact - 1.0).abs() < 0.03));
}

#[test]
fn a_ball_gives_the_air_the_momentum_it_loses() {
    let grid = Grid::new([16; 3], [1.0 / 16.0; 3], [LOOP; 3]).unwrap();
    let fluid = Fluid::new(1.0, 0.01).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, still).unwrap();
    let mut body = Body::new(&Sphere::new(0.2).unwrap(), 0.1, DVec3::new(0.4, 0.5, 0.52)).unwrap();
    body.velocity = DVec3::new(1.0, 0.3, 0.0);
    let start = body.velocity * body.mass();
    let extra = body.mass() - body.volume();
    flow.add_body(body).unwrap();
    flow.advance(0.2).unwrap();
    let speed = flow.bodies()[0].velocity;
    // Le débit moyen compte le corps comme du fluide de même volume.
    let total = flow.mean_velocity() + extra * speed;
    println!("élan {total:.5} au lieu de {start:.5}, boule à {speed:.3}");
    assert!(speed.x < 0.7 && (total - start).length() < 0.02 * start.length());
}

/// Cylindre chaud de rayon `0,2 L` au centre d'une boîte froide : Nusselt moyen fondé sur
/// `L`, au cylindre puis aux parois.
fn hot_cylinder(cells: usize, rayleigh: f64) -> [f64; 2] {
    let h = 1.0 / cells as f64;
    let grid = Grid::new([cells, 1, cells], [h; 3], [STILL, LOOP, STILL]).unwrap();
    // Unités : L = ΔT = g β = 1.
    let nu = (0.71 / rayleigh).sqrt();
    let cold = ThermalWall::Temperature(0.0);
    let heat = (Heat::new(nu / 0.71, 1.0, 1.0, 0.0).unwrap())
        .with_walls(0, cold, cold)
        .and_then(|heat| heat.with_walls(2, cold, cold))
        .unwrap();
    let mut flow = Flow::new(grid, Fluid::new(1.0, nu).unwrap(), DVec3::NEG_Z, still)
        .unwrap()
        .with_heat(heat, |_| 0.0)
        .unwrap()
        .with_compute(Compute::serial())
        .with_volume_error(1e-8)
        .unwrap();
    let shape = Cylinder::new(1.0, 0.2).unwrap();
    let body = Body::new(&shape, 1.0, DVec3::new(0.5, 0.5 * h, 0.5)).unwrap();
    let mut body = held(body.with_heat(f64::INFINITY, 1.0).unwrap());
    body.orientation = DQuat::from_rotation_x(FRAC_PI_2);
    flow.add_body(body).unwrap();
    let unit = 2.0 * PI * 0.2 * h * nu / 0.71;
    let mut last = 0.0;
    loop {
        flow.advance(2.0).unwrap();
        let given = -flow.bodies()[0].heat_received() / 2.0 / unit;
        let done = (given - last).abs() < 1e-4 * given;
        last = given;
        assert!(flow.time() < 200.0);
        if done {
            let walls: f64 = [0, 2].into_iter().flat_map(|a| flow.wall_heat(a)).sum();
            println!("cylindre, {cells} mailles, Ra {rayleigh:e} : Nu {last:.4}");
            return [last, -walls / unit];
        }
    }
}

#[test]
fn a_hot_cylinder_heats_a_box_like_published() {
    // Shu et Zhu, rapportés par Feldman et Gulberg, fois π/2 (autre longueur).
    for (rayleigh, published) in [(1e4, 3.24 * FRAC_PI_2), (1e5, 4.86 * FRAC_PI_2)] {
        let [body, walls] = hot_cylinder(32, rayleigh);
        assert!((body / walls - 1.0).abs() < 2e-3, "{body} {walls}");
        assert!((body / published - 1.0).abs() < 0.06, "{body} {published}");
    }
}

/// Bille de ten Cate et al. (2002) : plus grande vitesse de chute rapportée à `u∞`.
fn settling(per_diameter: usize, [density, viscosity, limit]: [f64; 3]) -> f64 {
    let d = 0.015;
    let cells = [0.1, 0.1, 0.16].map(|l: f64| (l * per_diameter as f64 / d).round() as usize);
    let sides = [
        0.1 / cells[0] as f64,
        0.1 / cells[1] as f64,
        0.16 / cells[2] as f64,
    ];
    let grid = Grid::new(cells, sides, [STILL; 3]).unwrap();
    let fluid = Fluid::new(density, viscosity).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::NEG_Z * 9.81, still)
        .unwrap()
        .with_volume_error(1e-6)
        .unwrap();
    let ball = Sphere::new(0.5 * d).unwrap();
    let mass = 1120.0 * PI * d * d * d / 6.0;
    let at = DVec3::new(0.05, 0.05, 0.12 + 0.5 * d);
    flow.add_body(Body::new(&ball, mass, at).unwrap()).unwrap();
    let mut fastest = 0.0f64;
    while flow.bodies()[0].position.z > 0.03 {
        flow.advance(0.02).unwrap();
        let speed = -flow.bodies()[0].velocity.z;
        fastest = fastest.max(speed);
        if speed < 0.95 * fastest {
            break;
        }
    }
    println!(
        "bille, {per_diameter} mailles par diamètre : {:.4}",
        fastest / limit
    );
    fastest / limit
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn a_ball_settles_as_measured_by_ten_cate() {
    let case = [960.0, 0.058, 0.128];
    let [coarse, fine] = [4, 8].map(|n| settling(n, case) / 0.955 - 1.0);
    assert!(fine.abs() < 0.12 && fine.abs() < 0.6 * coarse.abs());
}

/// Coefficient de traînée d'un corps de taille 1 tiré à la vitesse 1 dans l'air calme
/// (`Re = 10⁴`), en moyenne du deuxième au sixième diamètre.
fn towed(per_size: usize, cube: bool) -> f64 {
    let h = 1.0 / per_size as f64;
    let cells = [9 * per_size, 4 * per_size, 4 * per_size];
    let grid = Grid::new(cells, [h; 3], [STILL; 3]).unwrap();
    let fluid = Fluid::new(1.0, 1e-4).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, still)
        .unwrap()
        .with_volume_error(1e-6)
        .and_then(|flow| flow.with_subgrid(0.17, 1.0))
        .unwrap();
    let at = DVec3::new(1.5, 2.03, 1.98);
    let (body, area) = if cube {
        let shape = Cuboid::new(DVec3::splat(0.5)).unwrap();
        (Body::new(&shape, 1.0, at), 1.0)
    } else {
        (Body::new(&Sphere::new(0.5).unwrap(), 1.0, at), FRAC_PI_4)
    };
    let mut body = held(body.unwrap());
    body.velocity = DVec3::X;
    flow.add_body(body).unwrap();
    flow.advance(2.0).unwrap();
    flow.advance(4.0).unwrap();
    let drag = -flow.bodies()[0].received()[0].x / 4.0 / (0.5 * area);
    println!("cube {cube}, {per_size} mailles : Cx {drag:.3}");
    drag
}

#[test]
fn fast_air_drags_bodies_a_few_cells_wide() {
    // Clift et Gauvin, 0,41 à 0,42 ; cube de face, 1,05.
    let ball = towed(3, false);
    assert!((ball / 0.42 - 1.0).abs() < 0.15);
    let cube = towed(3, true);
    assert!(cube > 0.5 && cube < 1.1);
}

#[test]
#[ignore = "mesure, à lancer avec --release"]
fn probe_finer_towed_bodies() {
    towed(6, false);
    towed(6, true);
}

#[test]
fn a_body_on_the_floor_in_the_wind_leaves_no_mad_speed() {
    // Cube posé, dont les bords tombent sur ceux des mailles : fentes d'épaisseur nulle.
    let grid = Grid::new([12, 12, 10], [0.1; 3], [STILL; 3]).unwrap();
    let mut flow = Flow::new(
        grid,
        Fluid::new(1.2, 1.8e-5).unwrap(),
        DVec3::NEG_Z * 9.81,
        still,
    )
    .unwrap()
    .with_subgrid(0.17, 1.0)
    .and_then(|flow| flow.with_volume_error(1e-5))
    .unwrap();
    flow.set_force(|x| DVec3::X * if x.x < 0.2 && x.z < 0.5 { 5.0 } else { 0.0 })
        .unwrap();
    for (x, sway) in [(0.6, 1e-3), (0.95, -1e-3)] {
        let cube = Cuboid::new(DVec3::splat(0.15)).unwrap();
        let mut body = held(Body::new(&cube, 10.0, DVec3::new(x, 0.6, 0.15)).unwrap());
        body.velocity.y = sway;
        flow.add_body(body).unwrap();
    }
    for _ in 0..10 {
        flow.advance(0.5).unwrap();
        let fastest = (0..3)
            .flat_map(|a| flow.velocity(a))
            .fold(0.0, |m: f64, u| m.max(u.abs()));
        assert!(fastest < 6.0, "{fastest} m/s à {} s", flow.time());
    }
}

// ---- Tourbillons de sous-maille ----

/// Panache turbulent au-dessus d'une source de flottabilité 1 (m⁴/s³), dans une pièce
/// large de deux hauteurs : `w F^(−1/3) z^(1/3)` et `g β ΔT F^(−2/3) z^(5/3)` moyens sur
/// l'axe, entre 0,4 et 0,7 fois la hauteur.
fn plume(up: usize) -> [f64; 2] {
    let h = 1.0 / up as f64;
    let grid = Grid::new([2 * up, 2 * up, up], [h; 3], [STILL; 3]).unwrap();
    let heat = Heat::new(1e-5 / 0.71, 1.0, 1.0, 0.0).unwrap().bounded();
    let fluid = Fluid::new(1.0, 1e-5).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::NEG_Z, still)
        .unwrap()
        .with_heat(heat, |_| 0.0)
        .and_then(|flow| flow.with_subgrid(0.17, 1.0 / 3.0))
        .unwrap();
    let mut power: Vec<f64> = (0..grid.len())
        .map(|i| {
            let x = grid.cell_center(i);
            let away = (x - DVec3::new(1.0, 1.0, 0.0)).truncate().length();
            f64::from(u8::from(away < 0.07 && x.z < h))
        })
        .collect();
    let total = power.iter().sum::<f64>() * grid.cell_volume();
    power.iter_mut().for_each(|q| *q /= total);
    flow.set_heat_source(&power).unwrap();
    flow.advance(2.0).unwrap();
    let count = 150;
    let mut means = [0.0; 2];
    let heights: Vec<usize> = (0..up)
        .filter(|k| (0.4..0.7).contains(&((*k as f64 + 0.5) * h)))
        .collect();
    for _ in 0..count {
        flow.advance(0.03).unwrap();
        for &k in &heights {
            // Les quatre colonnes qui touchent l'axe.
            for (x, y) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let i = grid.index([up - 1 + x, up - 1 + y, k]).unwrap();
                means[0] += flow.velocity(2)[i] * (k as f64 * h).cbrt();
                let center = (k as f64 + 0.5) * h;
                means[1] += flow.temperature().unwrap()[i] * center.powf(5.0 / 3.0);
            }
        }
    }
    let means = means.map(|m| m / (4 * count * heights.len()) as f64);
    println!("panache, {up} mailles : {means:.2?} (mesuré 3,4 et 9,4)");
    means
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn a_turbulent_plume_rises_as_measured() {
    // Mesures publiées, réunies par Shabbir et George : 3,4 à 4,7, et 9,1 à 14,3.
    let [speed, heat] = plume(24);
    assert!(speed > 3.1 && speed < 4.7 && heat > 6.5 && heat < 11.0);
}

// ---- Interface ----

#[test]
fn the_number_of_threads_does_not_change_a_bit() {
    let run = |compute| {
        let mut flow = heated_box(true).with_compute(compute);
        flow.advance(0.02).unwrap();
        let body = flow.bodies()[0].clone();
        let velocity = [0, 1, 2].map(|a| flow.velocity(a).to_vec());
        (
            velocity,
            flow.temperature().unwrap().to_vec(),
            body.received(),
        )
    };
    let one = run(Compute::serial());
    assert!(one == run(Compute::with_threads(3).unwrap()));
}

#[test]
fn a_long_advance_from_rest_splits_the_time() {
    // Au repos, la vitesse n'annonce pas le mouvement que la source va créer.
    let mut flow = heated_box(false);
    assert!(flow.advance(0.5).unwrap() > 5);
    assert!((flow.time() - 0.5).abs() < 1e-12);
}

#[test]
fn impossible_gases_and_bodies_are_refused() {
    let grid = Grid::new([4; 3], [0.1; 3], [STILL; 3]).unwrap();
    let refused = |e: FluidError| matches!(e, FluidError::InvalidInput(_));
    let heat = Heat::new(0.03, 1000.0, 0.0, 300.0).unwrap();
    assert!(refused(heat.as_gas(0.0).unwrap_err()));
    assert!(refused(heat.with_sutherland(-1.0).unwrap_err()));
    let flow = |nu| Flow::new(grid, Fluid::new(1.2, nu).unwrap(), DVec3::ZERO, still).unwrap();
    let gas = heat.as_gas(1e5).unwrap();
    assert!(refused(flow(1e-5).with_heat(gas, |_| -3.0).unwrap_err()));
    // Constante du gaz plus grande que la chaleur massique.
    let light = Heat::new(0.03, 100.0, 0.0, 300.0).unwrap().as_gas(1e5);
    let light = flow(1e-5).with_heat(light.unwrap(), |_| 300.0);
    assert!(refused(light.unwrap_err()));
    let ball = Body::new(&Sphere::new(0.1).unwrap(), 1.0, DVec3::splat(0.2)).unwrap();
    assert!(refused(ball.clone().with_heat(0.0, 300.0).unwrap_err()));
    assert!(refused(flow(0.0).add_body(ball).unwrap_err()));
    assert!(refused(flow(1e-5).set_force(|_| DVec3::NAN).unwrap_err()));
    assert!(refused(flow(1e-5).advance(0.0).unwrap_err()));
}
