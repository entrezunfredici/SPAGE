use engine_core::DVec3;

use super::*;
use crate::forcefield::{Field, angstroms};

fn element(symbol: &str) -> &'static Element {
    Element::find(symbol).expect("élément proposé")
}

/// Un centre, des voisins liés à lui, puis les hydrogènes manquants ; au repos.
fn around(centre: &str, others: &[(&str, u32)]) -> Molecule {
    let mut molecule = Molecule::new();
    molecule.add(element(centre)).unwrap();
    for &(symbol, order) in others {
        molecule.attach(0, element(symbol), order).unwrap();
    }
    molecule.fill_hydrogens().unwrap();
    assert!(relax(&mut molecule), "{}", molecule.formula());
    molecule
}

fn benzene() -> Molecule {
    let mut ring = Molecule::new();
    ring.add(element("C")).unwrap();
    for i in 1..6 {
        ring.attach(i - 1, element("C"), 1 + (i as u32 % 2))
            .unwrap();
    }
    ring.bond(5, 0, 1).unwrap();
    ring.fill_hydrogens().unwrap();
    assert!(relax(&mut ring));
    ring
}

/// Acide aminé : azote, amide ou amine, carbonyle et hydroxyle.
fn glycine() -> Molecule {
    let mut m = Molecule::new();
    m.add(element("N")).unwrap();
    m.attach(0, element("C"), 1).unwrap();
    m.attach(1, element("C"), 1).unwrap();
    m.attach(2, element("O"), 2).unwrap();
    m.attach(2, element("O"), 1).unwrap();
    m.fill_hydrogens().unwrap();
    assert!(relax(&mut m));
    m
}

fn distance(m: &Molecule, a: usize, b: usize) -> f64 {
    m.atoms()[a].position.distance(m.atoms()[b].position) / ANGSTROM
}

fn angle(m: &Molecule, a: usize, b: usize, c: usize) -> f64 {
    let p = |i: usize| m.atoms()[i].position;
    (p(a) - p(b)).angle_between(p(c) - p(b)).to_degrees()
}

fn close(got: f64, want: f64, tolerance: f64) {
    assert!((got - want).abs() <= tolerance, "{got} au lieu de {want}");
}

#[test]
fn electrons_fill_the_subshells() {
    let oxygen = element("O").configuration();
    assert_eq!(oxygen, [(1, 'S', 2), (2, 'S', 2), (2, 'P', 4)]);
    assert_eq!(element("O").outer_electrons(), 6);
    assert_eq!(element("Na").outer_electrons(), 1);
    assert_eq!(element("Br").outer_electrons(), 7);
    for e in ELEMENTS {
        let total: u32 = e.configuration().iter().map(|s| s.2).sum();
        assert_eq!(total, e.number);
    }
}

#[test]
fn valences_and_formulas_are_checked() {
    let water = around("O", &[]);
    assert_eq!(water.formula(), "H2O");
    assert_eq!(water.lone_pairs(0), 2);
    let mut full = water.clone();
    assert_eq!(full.attach(0, element("H"), 1), Err(Error::Valence));
    assert_eq!(full.attach(1, element("H"), 1), Err(Error::Valence));
    assert_eq!(full.bond(1, 2, 1), Err(Error::Valence));
    assert_eq!(full.bonds().len(), 2);
    assert_eq!(around("C", &[("O", 2)]).formula(), "CH2O");
    assert_eq!(
        around("S", &[("O", 2), ("O", 2), ("O", 1), ("O", 1)]).formula(),
        "H2O4S"
    );
    assert_eq!(benzene().formula(), "C6H6");
    assert_eq!(glycine().formula(), "C2H5NO2");
    let mut alone = Molecule::new();
    alone.add(element("Ar")).unwrap();
    assert_eq!(alone.attach(0, element("H"), 1), Err(Error::Valence));
}

/// Longueurs (Å) et angles mesurés, NIST CCCBDB, écrits de mémoire.
#[test]
fn shapes_at_rest_are_close_to_measured_ones() {
    let water = around("O", &[]);
    close(distance(&water, 0, 1), 0.958, 0.04);
    close(angle(&water, 1, 0, 2), 104.5, 3.0);
    let methane = around("C", &[]);
    close(distance(&methane, 0, 1), 1.087, 0.04);
    close(angle(&methane, 1, 0, 2), 109.47, 1.0);
    let ammonia = around("N", &[]);
    close(distance(&ammonia, 0, 1), 1.012, 0.04);
    close(angle(&ammonia, 1, 0, 2), 106.7, 3.0);
    let dioxide = around("C", &[("O", 2), ("O", 2)]);
    close(distance(&dioxide, 0, 1), 1.162, 0.05);
    close(angle(&dioxide, 1, 0, 2), 180.0, 0.5);
    let ethane = around("C", &[("C", 1)]);
    close(distance(&ethane, 0, 1), 1.535, 0.04);
    let ethylene = around("C", &[("C", 2)]);
    close(distance(&ethylene, 0, 1), 1.339, 0.04);
    let acetylene = around("C", &[("C", 3)]);
    close(distance(&acetylene, 0, 1), 1.203, 0.04);
    let ring = benzene();
    for i in 0..6 {
        close(distance(&ring, i, (i + 1) % 6), 1.397, 0.04);
    }
    // Le cycle est plat.
    let p = |i: usize| ring.atoms()[i].position / ANGSTROM;
    let normal = (p(1) - p(0)).cross(p(2) - p(0)).normalize();
    for i in 0..ring.atoms().len() {
        close(normal.dot(p(i) - p(0)), 0.0, 0.05);
    }
    let sulfur = around("S", &[("F", 1); 6]);
    for i in 2..7 {
        let a = angle(&sulfur, 1, 0, i);
        assert!((a - 90.0).abs() < 1.0 || (a - 180.0).abs() < 1.0, "{a}");
    }
}

#[test]
fn the_gradient_is_the_slope_of_the_energy() {
    let sulfuric = around("S", &[("O", 2), ("O", 2), ("O", 1), ("O", 1)]);
    let phosphine = around("P", &[]);
    let mut waters = around("O", &[]);
    waters.add(element("O")).unwrap();
    waters.fill_hydrogens().unwrap();
    let hypervalent = around("P", &[("F", 1); 5]);
    for molecule in [
        glycine(),
        benzene(),
        sulfuric,
        phosphine,
        waters,
        hypervalent,
    ] {
        let field = Field::new(&molecule);
        let mut at = angstroms(&molecule);
        // Hors du repos, pour que tous les termes tirent.
        for (i, x) in at.iter_mut().enumerate() {
            let k = i as f64;
            *x += 0.15 * DVec3::new((3.0 * k).sin(), (5.0 * k).cos(), (7.0 * k).sin());
        }
        let mut gradient = vec![DVec3::ZERO; at.len()];
        let mut scratch = gradient.clone();
        field.evaluate(&at, &mut gradient);
        for i in 0..at.len() {
            for axis in 0..3 {
                let mut total = |shift: f64| {
                    let mut moved = at.clone();
                    moved[i][axis] += shift;
                    field.evaluate(&moved, &mut scratch).iter().sum::<f64>()
                };
                let slope = (total(1e-6) - total(-1e-6)) / 2e-6;
                let tolerance = 1e-5 * (1.0 + slope.abs());
                close(gradient[i][axis], slope, tolerance);
            }
        }
    }
}

/// Deux atomes et un ressort : `ω = √(k / μ)`, solution exacte.
#[test]
fn a_diatomic_vibrates_like_its_spring() {
    let mut hydrogen = Molecule::new();
    hydrogen.add(element("H")).unwrap();
    hydrogen.fill_hydrogens().unwrap();
    assert!(relax(&mut hydrogen));
    let rest = 0.708;
    close(distance(&hydrogen, 0, 1), rest, 1e-5);
    let stiffness = 664.12 * 0.712 * 0.712 / (rest * rest * rest);
    let newtons = stiffness * KCAL_PER_MOL / (ANGSTROM * ANGSTROM);
    let omega = (newtons / (0.5 * 1.008 * DALTON)).sqrt();
    let wave = omega / (std::f64::consts::TAU * 299_792_458.0 * 100.0);
    let found = frequencies(&hydrogen);
    assert_eq!(found.len(), 1);
    close(found[0], wave, 1e-4 * wave);

    // La dynamique a la même période : après une période, l'écart revient.
    let mut run = Dynamics::new(&hydrogen, 100.0);
    let gap = |d: &Dynamics| d.positions()[0].distance(d.positions()[1]) / ANGSTROM;
    let period = std::f64::consts::TAU / omega;
    let steps = 2000;
    let mut widest: f64 = 0.0;
    for _ in 0..steps {
        run.step(period / f64::from(steps));
        widest = widest.max((gap(&run) - rest).abs());
    }
    assert!(widest > 0.01);
    close(gap(&run), rest, 0.01 * widest);
}

/// Mesuré pour l'eau : 1595, 3657 et 3756 cm⁻¹ (de mémoire). UFF n'est pas ajusté sur les
/// vibrations : seuls les trois modes et leur ordre de grandeur sont attendus.
#[test]
fn water_has_three_vibrations_of_the_right_size() {
    let found = frequencies(&around("O", &[]));
    assert_eq!(found.len(), 3);
    close(found[0], 1595.0, 0.25 * 1595.0);
    close(found[1], 3657.0, 0.15 * 3657.0);
    close(found[2], 3756.0, 0.15 * 3756.0);
    assert!(frequencies(&around("C", &[("O", 2), ("O", 2)])).len() == 4);
    assert!(frequencies(&glycine()).iter().all(|&w| w > 0.0));
}

#[test]
fn a_moving_molecule_keeps_its_energy_and_its_place() {
    let molecule = glycine();
    let rest = energy(&molecule).total();
    let mut run = Dynamics::new(&molecule, 300.0);
    close(run.temperature(), 600.0, 1e-6);
    let start = run.potential() + run.kinetic();
    close(run.potential(), rest, 1e-25);
    let mut warmth = 0.0;
    let mut worst: f64 = 0.0;
    let steps = 20_000;
    for _ in 0..steps {
        run.step(0.25 * FEMTOSECOND);
        warmth += run.temperature() / f64::from(steps);
        worst = worst.max((run.potential() + run.kinetic() - start).abs());
    }
    assert!(worst < 0.01 * (start - rest), "{worst} {}", start - rest);
    assert!((200.0..450.0).contains(&warmth), "{warmth}");
    let masses: Vec<f64> = molecule
        .atoms()
        .iter()
        .map(|a| a.element.mass * DALTON)
        .collect();
    let centre: DVec3 = (run.positions().iter().zip(&masses))
        .map(|(x, m)| *x * (m / molecule.mass()))
        .sum();
    assert!(centre.length() < 1e-6 * ANGSTROM);
}

/// Barrière mesurée de l'éthane : environ 2,9 kcal/mol (de mémoire). UFF la donne par le
/// terme de torsion (`V = 2,119`) et les contacts entre hydrogènes.
#[test]
fn ethane_prefers_the_staggered_shape() {
    let ethane = around("C", &[("C", 1)]);
    let mut eclipsed = ethane.clone();
    // Tourne les hydrogènes du second carbone de 60 degrés autour de la liaison.
    let [a, b] = [0, 1].map(|i| ethane.atoms()[i].position);
    let turn = engine_core::DQuat::from_axis_angle((b - a).normalize(), 60f64.to_radians());
    let moved: Vec<DVec3> = (0..ethane.atoms().len())
        .map(|i| {
            let p = ethane.atoms()[i].position;
            if ethane.neighbours(i).any(|n| n.0 == 1) && i != 0 {
                b + turn * (p - b)
            } else {
                p
            }
        })
        .collect();
    eclipsed.place(moved.into_iter());
    let barrier = (energy(&eclipsed).total() - energy(&ethane).total()) / KCAL_PER_MOL;
    close(barrier, 2.9, 0.4);
}

/// Un atome aligné par mégarde bloquait la recherche : acides, alcools et chaînes.
#[test]
fn bent_groups_settle() {
    let acid = around("C", &[("C", 1)]);
    let mut acetic = acid.clone();
    let hydrogens: Vec<usize> = (acetic.neighbours(1).map(|n| n.0))
        .filter(|&n| n != 0)
        .collect();
    let mut sorted = hydrogens.clone();
    sorted.sort_unstable_by(|a, b| b.cmp(a));
    for h in sorted {
        acetic.remove(h).unwrap();
    }
    acetic.attach(1, element("O"), 2).unwrap();
    acetic.attach(1, element("O"), 1).unwrap();
    acetic.fill_hydrogens().unwrap();
    assert!(relax(&mut acetic));
    assert_eq!(acetic.formula(), "C2H4O2");
    let waves = frequencies(&acetic);
    assert!(
        waves.iter().all(|&w| (0.0..5000.0).contains(&w)),
        "{waves:?}"
    );
}

#[test]
fn every_element_and_every_edit_stays_finite() {
    for e in ELEMENTS {
        let mut m = Molecule::new();
        m.add(e).unwrap();
        m.fill_hydrogens().unwrap();
        assert!(relax(&mut m), "{}", e.symbol);
        assert!(energy(&m).total().is_finite());
        assert!(
            frequencies(&m).iter().all(|w| w.is_finite()),
            "{}",
            e.symbol
        );
    }
    let mut m = glycine();
    while !m.atoms().is_empty() {
        m.remove(0).unwrap();
        relax(&mut m);
        assert!(energy(&m).total().is_finite());
        let mut run = Dynamics::new(&m, 1000.0);
        run.step(0.25 * FEMTOSECOND);
        assert!(run.positions().iter().all(|p| p.is_finite()));
    }
}

/// Un ion posé à côté des autres, avec sa charge.
fn ion(molecule: &mut Molecule, symbol: &str, charge: i32) -> usize {
    let index = molecule.add(element(symbol)).unwrap();
    molecule.set_charge(index, charge).unwrap();
    index
}

/// CO : `C⁻≡O⁺` ; ozone ; nitrométhane ; ammonium.
#[test]
fn formal_charges_open_the_missing_molecules() {
    let mut monoxide = Molecule::new();
    ion(&mut monoxide, "C", -1);
    monoxide.attach(0, element("O"), 1).unwrap();
    monoxide.set_charge(1, 1).unwrap();
    monoxide.bond(0, 1, 3).unwrap();
    assert!(relax(&mut monoxide));
    assert_eq!((monoxide.unpaired(), monoxide.net_charge()), (0, 0));
    close(distance(&monoxide, 0, 1), 1.128, 0.08);

    let mut ozone = Molecule::new();
    ion(&mut ozone, "O", 1);
    ozone.attach(0, element("O"), 2).unwrap();
    ozone.attach(0, element("O"), 1).unwrap();
    ozone.set_charge(2, -1).unwrap();
    assert!(relax(&mut ozone));
    assert_eq!(ozone.unpaired(), 0);
    close(angle(&ozone, 1, 0, 2), 116.8, 8.0);

    let mut ammonium = Molecule::new();
    ion(&mut ammonium, "N", 1);
    ammonium.fill_hydrogens().unwrap();
    assert!(relax(&mut ammonium));
    assert_eq!(ammonium.formula(), "H4N");
    close(angle(&ammonium, 1, 0, 2), 109.47, 2.0);
    close(charges(&ammonium).iter().sum::<f64>(), 1.0, 1e-9);
}

/// Formes VSEPR : bipyramide, balançoire, T et plan carré.
#[test]
fn five_and_six_domains_take_their_shapes() {
    let phosphorus = around("P", &[("F", 1); 5]);
    let wide: Vec<f64> = (1..=5)
        .flat_map(|a| (a + 1..=5).map(move |b| (a, b)))
        .map(|(a, b)| angle(&phosphorus, a, 0, b))
        .collect();
    let count = |want: f64| wide.iter().filter(|&&a| (a - want).abs() < 4.0).count();
    assert_eq!(
        (count(180.0), count(120.0), count(90.0)),
        (1, 3, 6),
        "{wide:?}"
    );
    let mut xenon = Molecule::new();
    xenon.add(element("Xe")).unwrap();
    for _ in 0..4 {
        xenon.attach(0, element("F"), 1).unwrap();
    }
    assert!(relax(&mut xenon));
    for i in 1..=4 {
        let sum = (1..=4).filter(|&j| j != i).map(|j| angle(&xenon, i, 0, j));
        close(sum.sum::<f64>(), 360.0, 6.0);
    }
}

/// Dimère de l'eau : mesuré `O···O = 2,98 Å` et environ 5 kcal/mol (de mémoire).
#[test]
fn two_waters_make_a_hydrogen_bond() {
    let water = around("O", &[]);
    let alone = energy(&water).total();
    let mut pair = water.clone();
    pair.add(element("O")).unwrap();
    pair.attach(3, element("H"), 1).unwrap();
    pair.attach(3, element("H"), 1).unwrap();
    assert!(relax(&mut pair));
    let gap = distance(&pair, 0, 3);
    let held = (2.0 * alone - energy(&pair).total()) / KCAL_PER_MOL;
    close(gap, 2.98, 0.3);
    close(held, 5.0, 2.5);
    assert!(energy(&pair).electrostatic < 0.0);
}

/// Sel : les ions s'attirent ; la fiche retrouve NaCl et MgO.
#[test]
fn salts_hold_together_and_give_crystals() {
    let mut salt = Molecule::new();
    ion(&mut salt, "Na", 1);
    ion(&mut salt, "Cl", -1);
    assert!(relax(&mut salt));
    close(distance(&salt, 0, 1), 2.36, 0.6);
    let sheet = matter(&salt).unwrap();
    assert_eq!((sheet.class, sheet.state), (Class::Ionic, State::Solid));
    close(sheet.density, 2165.0, 200.0);
    close(sheet.melting, 1074.0, 80.0);
    assert!(sheet.soluble && sheet.buildable());
    let mut magnesia = Molecule::new();
    ion(&mut magnesia, "Mg", 2);
    ion(&mut magnesia, "O", -2);
    relax(&mut magnesia);
    let sheet = matter(&magnesia).unwrap();
    close(sheet.density, 3580.0, 300.0);
    close(sheet.melting, 3125.0, 400.0);
}

#[test]
fn known_and_organic_bodies_behave_as_measured() {
    let water = matter(&around("O", &[])).unwrap();
    assert_eq!(
        (water.state, water.method),
        (State::Liquid, Method::Measured)
    );
    assert!(water.combustion.is_none() && !water.buildable());
    let methane = matter(&around("C", &[])).unwrap();
    assert_eq!(methane.state, State::Gas);
    close(methane.combustion.unwrap(), 50.0e6, 2e6);
    let ethanol = matter(&around("C", &[("C", 1)])).unwrap();
    assert_eq!(ethanol.state, State::Gas);
    let mut alcohol = Molecule::new();
    alcohol.add(element("C")).unwrap();
    alcohol.attach(0, element("C"), 1).unwrap();
    alcohol.attach(1, element("O"), 1).unwrap();
    alcohol.fill_hydrogens().unwrap();
    relax(&mut alcohol);
    let sheet = matter(&alcohol).unwrap();
    assert_eq!((sheet.state, sheet.method), (State::Liquid, Method::Joback));
    close(sheet.boiling.unwrap(), 351.4, 25.0);
    close(sheet.density, 789.0, 80.0);
    assert!(sheet.soluble);
    let glycine = matter(&glycine()).unwrap();
    assert_eq!(glycine.state, State::Solid);
    assert!(glycine.buildable());
}

#[test]
fn stability_separates_the_sturdy_from_the_dangerous() {
    let judged = |m: &Molecule| analyse(m).verdict;
    assert_eq!(judged(&around("O", &[])), Verdict::Stable);
    assert_eq!(judged(&benzene()), Verdict::Stable);
    assert_eq!(judged(&around("C", &[("C", 3)])), Verdict::Explosive);
    let mut peroxide = Molecule::new();
    peroxide.add(element("O")).unwrap();
    peroxide.attach(0, element("O"), 1).unwrap();
    peroxide.fill_hydrogens().unwrap();
    relax(&mut peroxide);
    let found = analyse(&peroxide);
    assert_eq!(found.verdict, Verdict::Explosive);
    close(found.holds_until.unwrap(), 411.0, 5.0);
    let mut radical = Molecule::new();
    radical.add(element("O")).unwrap();
    radical.attach(0, element("H"), 1).unwrap();
    assert_eq!(judged(&radical), Verdict::Radical);
    // Enthalpies de formation par les énergies de liaison et mesurées (kJ/mol).
    close(analyse(&around("N", &[])).formation.unwrap(), -45.9e3, 1.0);
}

/// Les liaisons faibles cassent les premières, et les fortes tiennent.
#[test]
fn heat_breaks_weak_bonds_first() {
    let run = |molecule: &Molecule, temperature: f64| {
        let mut run = Dynamics::reactive(molecule, temperature);
        for _ in 0..40_000 {
            run.step(0.25 * FEMTOSECOND);
        }
        assert!(run.positions().iter().all(|p| p.is_finite()));
        run.reactions()
    };
    let water = around("O", &[]);
    assert_eq!(run(&water, 300.0), (0, 0));
    // La liaison O–O (146 kJ/mol) cède bien avant les liaisons O–H (463).
    let mut peroxide = Molecule::new();
    peroxide.add(element("O")).unwrap();
    peroxide.attach(0, element("O"), 1).unwrap();
    peroxide.fill_hydrogens().unwrap();
    relax(&mut peroxide);
    assert!(run(&peroxide, 5000.0).0 > 0);
}
