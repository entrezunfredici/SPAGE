//! Réseaux, conducteurs et contacts face à des résultats connus.
//! Tolérances : `.agents/validation/reference-cases.md`.

use engine_core::DVec3;
use physics_electromagnetism::{
    Battery, Block, Branch, Conductor, ElectricError, Flow, Port, Shock, body_resistance,
    constriction, contact_voltage, heat_conductance, shock,
};

fn solve(nodes: usize, branches: &[Branch]) -> Result<Flow, ElectricError> {
    physics_electromagnetism::solve(nodes, branches, &vec![0.0; nodes])
}

fn branch(a: usize, b: usize, resistance: f64, emf: f64) -> Branch {
    Branch {
        ends: [a, b],
        resistance,
        emf,
    }
}

fn near(got: f64, wanted: f64, gap: f64) {
    assert!((got - wanted).abs() <= gap, "{got} au lieu de {wanted}");
}

/// Une source de 12 V et 1 Ω sur 2 Ω, puis 3 Ω et 6 Ω côte à côte.
#[test]
fn series_and_parallel() {
    let flow = solve(
        3,
        &[
            branch(0, 1, 1.0, 12.0),
            branch(1, 2, 2.0, 0.0),
            branch(2, 0, 3.0, 0.0),
            branch(2, 0, 6.0, 0.0),
        ],
    )
    .unwrap();
    for (got, wanted) in flow.currents.iter().zip([2.4, 2.4, 1.6, 0.8]) {
        near(*got, wanted, 1e-12);
    }
}

/// Le pont de Wheatstone : rien au milieu s'il est équilibré ; sinon la formule exacte.
#[test]
fn wheatstone_bridge() {
    let bridge = |x: f64| {
        let flow = solve(
            4,
            &[
                branch(3, 0, 1e-9, 10.0),
                branch(0, 1, 100.0, 0.0),
                branch(0, 2, 200.0, 0.0),
                branch(1, 3, 300.0, 0.0),
                branch(2, 3, x, 0.0),
                branch(1, 2, 50.0, 0.0),
            ],
        );
        flow.unwrap().currents[5]
    };
    near(bridge(600.0), 0.0, 1e-9);
    // Thévenin : tension à vide, et les deux côtés en parallèle.
    let open = 10.0 * (300.0 / 400.0 - 100.0 / 300.0);
    let inner = 100.0 * 300.0 / 400.0 + 200.0 * 100.0 / 300.0;
    near(bridge(100.0), open / (inner + 50.0), 1e-8);
}

/// Un cube de douze résistances de 1 Ω : 5/6 Ω entre coins opposés.
#[test]
fn cube_of_resistors() {
    let mut branches = vec![branch(7, 0, 1.0 / 6.0, 1.0)];
    for a in 0..8usize {
        for bit in [1, 2, 4] {
            if a & bit == 0 {
                branches.push(branch(a, a | bit, 1.0, 0.0));
            }
        }
    }
    near(solve(8, &branches).unwrap().currents[0], 1.0, 1e-12);
}

/// Réseau quelconque : courants nuls en somme à chaque nœud, et la source paie la chaleur.
#[test]
fn currents_balance_and_power_is_conserved() {
    let mut state = 12345u64;
    let mut random = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (state >> 33) as f64 / (1u64 << 31) as f64
    };
    // Deux parties sans lien, de 30 nœuds chacune.
    let mut branches = Vec::new();
    for k in 0..240 {
        let half = 30 * (k % 2);
        let [a, b] = [random(), random()].map(|x| half + (30.0 * x) as usize);
        let resistance = 10f64.powf(-6.0 + 6.0 * random());
        if a != b {
            let emf = if k % 12 < 2 { 12.0 * random() } else { 0.0 };
            branches.push(branch(a, b, resistance, emf));
        }
    }
    let flow = solve(60, &branches).unwrap();
    let mut sums = [0.0; 60];
    let (mut given, mut lost, mut most) = (0.0, 0.0, 0.0f64);
    for (branch, current) in branches.iter().zip(&flow.currents) {
        sums[branch.ends[0]] -= current;
        sums[branch.ends[1]] += current;
        given += branch.emf * current;
        lost += branch.resistance * current * current;
        most = most.max(current.abs());
    }
    assert!(given > 0.0);
    near(lost / given, 1.0, 1e-9);
    assert!(sums.iter().all(|sum| sum.abs() < 1e-8 * most), "{sums:?}");
}

#[test]
fn an_open_circuit_carries_nothing_and_bad_inputs_are_refused() {
    let flow = solve(3, &[branch(0, 1, 0.01, 12.0), branch(1, 2, 5.0, 0.0)]).unwrap();
    assert!(flow.currents.iter().all(|i| i.abs() < 1e-9));
    near(flow.potentials[1] - flow.potentials[0], 12.0, 1e-9);
    assert_eq!(flow.islands[0], flow.islands[2]);
    assert_eq!(solve(0, &[]).unwrap().currents, []);
    for bad in [
        branch(0, 0, 1.0, 0.0),
        branch(0, 3, 1.0, 0.0),
        branch(0, 1, 0.0, 0.0),
        branch(0, 1, 1.0, f64::NAN),
    ] {
        assert!(matches!(
            solve(3, &[bad]),
            Err(ElectricError::InvalidInput(_))
        ));
    }
}

/// Points des tables à d'autres températures que celles qui sont inscrites.
#[test]
fn resistivities_match_the_tables_between_their_points() {
    for (name, t, wanted, gap) in [
        ("CUIVRE", 500.0, 3.090, 0.01),
        ("CUIVRE", 900.0, 6.041, 0.01),
        ("ARGENT", 500.0, 2.875, 0.01),
        ("ARGENT", 1100.0, 7.215, 0.01),
        ("ALUMINIUM", 600.0, 6.13, 0.01),
        ("TUNGSTENE", 1200.0, 30.54, 0.01),
        ("TUNGSTENE", 2600.0, 77.98, 0.01),
        ("NICKEL", 1200.0, 46.62, 0.01),
        ("FER", 1300.0, 114.9, 0.01),
        ("ACIER INOX", 700.0, 99.2, 0.01),
        ("PLOMB", 273.0, 19.2, 0.01),
        ("OR", 273.0, 2.051, 0.01),
    ] {
        let got = Conductor::measured(name).unwrap().resistivity(t) * 1e8;
        assert!((got / wanted - 1.0).abs() < gap, "{name} {t} K : {got}");
    }
    let steel = Conductor::measured("ACIER").unwrap();
    near(steel.resistivity(293.0) * 1e8, 14.3, 0.02);
    assert!(Conductor::measured("PIN").is_none());
    assert!(Conductor::unknown_metal().resistivity(20.0) > 0.0);
}

/// Un kilomètre de cuivre de 1 mm² : environ 17 Ω, la valeur des électriciens.
#[test]
fn a_copper_wire() {
    let copper = Conductor::measured("CUIVRE").unwrap();
    near(copper.resistance(293.0, 1000.0, 1e-6), 16.78, 1e-9);
}

#[test]
fn contacts() {
    // Cuivre sur cuivre, 100 N, dureté 1 GPa : une tache de 178 µm, 47 µΩ.
    let r = constriction([1.678e-8; 2], 100.0, 1e9, 1e-4).unwrap();
    near(r, 47.0e-6, 0.1e-6);
    // Quatre fois plus de force : deux fois moins.
    let pressed = constriction([1.678e-8; 2], 400.0, 1e9, 1e-4).unwrap();
    near(r / pressed, 2.0, 1e-12);
    assert!(constriction([1e-8, 1e-8], 0.0, 1e9, 1e-4).is_err());
    // Tension de fusion du cuivre et de l'argent chez Holm : 0,43 et 0,37 V.
    near(contact_voltage(1357.8, 293.0), 0.43, 0.02);
    near(contact_voltage(1234.9, 293.0), 0.37, 0.02);
}

#[test]
fn a_battery_empties_and_boils() {
    let full = || Battery::new(0.25, 0.034, 17.0, 293.0).unwrap();
    let mut battery = full();
    near(battery.resistance(), 5e-3, 1e-15);
    // 12,7 V pour un acide de densité 1,28 ; 11,8 V à la fin.
    near(battery.emf(), 12.72, 1e-9);
    battery.advance(35.0, 3600.0, 293.0);
    near(battery.level(), 0.5, 1e-12);
    near(battery.emf(), 12.24, 1e-9);
    battery.advance(-35.0, 7200.0, 293.0);
    near(battery.level(), 1.0, 1e-12);
    battery.advance(70.0, 3601.0, 293.0);
    assert_eq!(battery.emf(), 0.0);
    // En court-circuit : 30 kW dans 17 kg, 1,6 K par seconde.
    let mut shorted = full();
    shorted.advance(2440.0, 1.0, 293.0);
    near(shorted.temperature() - 293.0, 1.62, 0.01);
    // Au repos elle refroidit : `exp(−h S t / C)`, soit 0,60 en 4 h.
    let hot = shorted.temperature() - 293.0;
    for _ in 0..1440 {
        shorted.advance(0.0, 10.0, 293.0);
    }
    let surface = 2.0 * 0.034 + 4.0 * 0.25 * 0.034f64.sqrt();
    let wanted = (-10.0 * surface * 14400.0 / (1080.0 * 17.0)).exp();
    near((shorted.temperature() - 293.0) / hot, wanted, 1e-3);
    shorted.advance(2440.0, 60.0, 293.0);
    assert!(shorted.dead() && shorted.emf() == 0.0);
}

/// Un contact qui couvre `low..high` sur la face de normale `normal`.
fn port(normal: DVec3, low: [f64; 3], high: [f64; 3]) -> Port {
    let [low, high] = [low, high].map(DVec3::from_array);
    let size = high - low;
    let flat = |a: usize| if normal[a] == 0.0 { size[a] } else { 1.0 };
    Port {
        normal,
        low,
        high,
        area: flat(0) * flat(1) * flat(2),
    }
}

/// Une barre prise par ses bouts : `S / L` exactement, et un courant uniforme.
#[test]
fn a_block_between_its_ends_is_a_bar() {
    let [a, b, c] = [0.5, 0.02, 0.05];
    let ends = [-1.0, 1.0].map(|s| port(DVec3::X * s, [s * a, -b, -c], [s * a, b, c]));
    let block = Block::new(DVec3::new(2.0 * a, 2.0 * b, 2.0 * c), None, &ends).unwrap();
    near(block.link(0, 1), 4.0 * b * c / (2.0 * a), 1e-12);
    let sum: DVec3 = block.currents(&[1.0, 0.0], 5.0).into_iter().sum();
    // `I L`, d'un bout à l'autre.
    near(sum.x, 5.0 * 4.0 * b * c, 1e-12);
    near(sum.y.hypot(sum.z), 0.0, 1e-12);
    // Un champ de 3 V/m pousse le même courant que 3 V entre les bouts d'un mètre.
    let (flows, pushed) = block.swirl(&vec![DVec3::X * 3.0; block.centers().len()], 5.0);
    near(pushed[1], 3.0 * 5.0 * block.link(0, 1), 1e-12);
    near(pushed[0] + pushed[1], 0.0, 1e-12);
    // Bouts reliés, le courant passe en entier ; à vide, la tension qui apparaît l'annule.
    let closed: DVec3 = flows.iter().sum();
    near(closed.x, pushed[1], 1e-12);
    let open: DVec3 = block.currents(&[0.0, 3.0], 5.0).into_iter().sum();
    near((open + closed).length(), 0.0, 1e-12);
}

/// Au travers d'une plaque : `S / épaisseur`. Dans une plaque large, entre deux petits contacts
/// ronds éloignés : `π e / ln(d/a)`, le plan infini, approché par des carrés.
#[test]
fn a_plate_is_not_a_bar() {
    let through =
        [-1.0, 1.0].map(|s| port(DVec3::Z * s, [-0.1, -0.1, s * 0.01], [0.1, 0.1, s * 0.01]));
    let block = Block::new(DVec3::new(0.2, 0.2, 0.02), None, &through).unwrap();
    near(block.link(0, 1), 0.04 / 0.02, 1e-9);
    let spots = [-1.0, 1.0].map(|s| {
        let x = s * 0.1;
        port(
            DVec3::Z,
            [x - 0.02, -0.02, 0.0005],
            [x + 0.02, 0.02, 0.0005],
        )
    });
    let block = Block::new(DVec3::new(1.0, 1.0, 0.001), None, &spots).unwrap();
    // Un carré de côté `c` vaut un rond de rayon 0,59 c.
    let wanted = std::f64::consts::PI * 0.001 / (0.2f64 / (0.59 * 0.04)).ln();
    let got = block.link(0, 1);
    println!("plaque : {got:e} pour {wanted:e}");
    near(got / wanted, 1.0, 0.2);
    // Comptée comme une barre, elle laisserait passer quatre fois trop.
    assert!(0.001 / 0.2 > 4.0 * got);
}

/// Chaque contact d'une pièce quelconque : la chaleur est ce que les contacts apportent.
#[test]
fn a_block_conserves_current() {
    let ports = [
        port(-DVec3::X, [-0.1, -0.05, -0.05], [-0.1, 0.0, 0.05]),
        port(DVec3::Z, [0.0, -0.02, 0.05], [0.04, 0.02, 0.05]),
        port(DVec3::Y, [0.05, 0.05, -0.05], [0.1, 0.05, 0.0]),
    ];
    let block = Block::new(DVec3::new(0.2, 0.1, 0.1), None, &ports).unwrap();
    // Un champ uniforme ne pousse pas plus d'un côté qu'il ne tire de l'autre.
    let e = DVec3::new(0.3, -0.7, 0.2);
    let (_, pushed) = block.swirl(&vec![e; block.centers().len()], 1.0);
    near(pushed.iter().sum::<f64>(), 0.0, 1e-12);
    // Et il équivaut à des contacts aux potentiels `E·x`, à la finesse des mailles près.
    let v = ports.map(|p| e.dot(0.5 * (p.low + p.high)));
    for p in 0..3 {
        let through: f64 = (0..3)
            .filter(|q| *q != p)
            .map(|q| block.link(p, q) * (v[p] - v[q]))
            .sum();
        near(pushed[p] / through, 1.0, 0.1);
    }
}

#[test]
fn heat_follows_the_current_and_the_body_resists() {
    // Cuivre à 293 K : 1 m de 1 cm² laisse passer 0,043 W/K, soit 427 W/(m·K), mesuré 400.
    let r = Conductor::measured("CUIVRE")
        .unwrap()
        .resistance(293.0, 1.0, 1e-4);
    near(heat_conductance(r, 293.0) / 1e-4, 400.0, 30.0);
    assert_eq!(body_resistance(12.7, false), 3250.0);
    near(body_resistance(160.0, false), 1612.5, 1e-9);
    assert_eq!(body_resistance(160.0, true), 1000.0);
    assert_eq!(shock(12.7 / 3250.0), Shock::Felt);
    assert_eq!(shock(0.5), Shock::Deadly);
}
