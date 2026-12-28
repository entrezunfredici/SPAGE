//! Les deux principes, les transformations d'un gaz parfait et les machines thermiques.
//! Formules et sources : `.agents/knowledge/physics/thermodynamics/heat-engines.md`.

use physics_thermal::{
    Balance, Contact, Cycle, GasState, IdealGas, SteamCycle, Substance, ThermalError, Thermostats,
    Transformation as T, Violation,
};

const ATMOSPHERE: f64 = 101_325.0;

fn close(found: f64, expected: f64, tolerance: f64, what: &str) {
    let error = (found - expected).abs() / expected.abs().max(1e-300);
    println!("{what} : {found:.6} pour {expected:.6} ({:.2e})", error);
    assert!(error <= tolerance, "{what} : {found} pour {expected}");
}

/// Un litre d'air à 300 K sous 1 bar.
fn liter() -> GasState {
    GasState::at_pressure(IdealGas::air(), 1e5, 300.0, 1e-3).unwrap()
}

/// `−∫ p dV` et `∫ T dS` par la méthode des trapèzes, le long du chemin rendu.
fn integrals(change: &physics_thermal::Change) -> [f64; 2] {
    let n = 2000;
    let states: Vec<GasState> = (0..=n)
        .map(|k| change.state(f64::from(k) / f64::from(n)).unwrap())
        .collect();
    states.windows(2).fold([0.0; 2], |[w, q], pair| {
        let (a, b) = (pair[0], pair[1]);
        [
            w - 0.5 * (a.pressure() + b.pressure()) * (b.volume() - a.volume()),
            q + 0.5 * (a.temperature() + b.temperature()) * (b.entropy() - a.entropy()),
        ]
    })
}

#[test]
fn slow_transformations_obey_both_principles() {
    let start = liter();
    let volume = 2.5e-3;
    for step in [
        T::Isochoric { temperature: 700.0 },
        T::Isobaric { volume },
        T::Isothermal { volume },
        T::Adiabatic { volume },
        T::Adiabatic { volume: 1e-4 },
        T::Polytropic {
            exponent: 1.25,
            volume,
        },
        T::Polytropic {
            exponent: 1.0 + 1e-12,
            volume,
        },
        T::Polytropic {
            exponent: -2.0,
            volume,
        },
    ] {
        let change = start.follow(step).unwrap();
        let scale = start.energy();
        let first = change.energy() - change.work() - change.heat();
        assert!(first.abs() < 1e-12 * scale, "{step:?} : {first} J");
        // Travail et chaleur, contre leurs intégrales le long du chemin.
        let [work, heat] = integrals(&change);
        assert!((work - change.work()).abs() < 1e-5 * scale, "{step:?}");
        assert!((heat - change.heat()).abs() < 1e-5 * scale, "{step:?}");
        // Le chemin mène à l'arrivée, et le retour annule tout.
        let last = change.state(1.0).unwrap();
        assert!((last.temperature() / change.end().temperature() - 1.0).abs() < 1e-12);
        let back = change.reversed().unwrap();
        assert_eq!((back.work(), back.heat()), (-change.work(), -change.heat()));
    }
}

#[test]
fn each_transformation_keeps_what_it_should() {
    let start = liter();
    let volume = 3e-3;
    let end = |step| start.follow(step).unwrap().end();
    close(end(T::Isobaric { volume }).pressure(), 1e5, 1e-12, "p");
    close(
        end(T::Isothermal { volume }).pressure(),
        1e5 / 3.0,
        1e-12,
        "p V",
    );
    let adiabatic = start.follow(T::Adiabatic { volume }).unwrap();
    assert_eq!(adiabatic.heat(), 0.0);
    assert!(adiabatic.entropy().abs() < 1e-14);
    close(
        adiabatic.end().pressure(),
        1e5 * 3f64.powf(-1.4),
        1e-12,
        "p V^1,4",
    );
    // À température constante, le travail est la variation d'énergie libre.
    let isothermal = start.follow(T::Isothermal { volume }).unwrap();
    close(
        isothermal.end().free_energy() - start.free_energy(),
        isothermal.work(),
        1e-10,
        "énergie libre",
    );
    close(
        isothermal.end().free_enthalpy() - start.free_enthalpy(),
        isothermal.work(),
        1e-10,
        "enthalpie libre",
    );
    // Relation de Mayer.
    let air = IdealGas::air();
    close(
        air.capacity_at_pressure() - air.capacity_at_volume(),
        air.constant(),
        1e-12,
        "c_p − c_v",
    );
}

#[test]
fn sudden_transformations_create_entropy() {
    let start = liter();
    let free = start.follow(T::FreeExpansion { volume: 2e-3 }).unwrap();
    assert_eq!((free.work(), free.heat(), free.energy()), (0.0, 0.0, 0.0));
    let expected = start.mass() * start.gas().constant() * 2f64.ln();
    close(free.entropy_created(300.0), expected, 1e-12, "Joule");
    assert!(free.reversed().is_none() && free.state(0.5).is_none());
    assert!(start.follow(T::FreeExpansion { volume: 5e-4 }).is_err());

    // Comprimé d'un coup puis relâché d'un coup, le gaz ne revient pas à son départ.
    let pressed = start.follow(T::Sudden { pressure: 4e5 }).unwrap();
    let back = (pressed.end()).follow(T::Sudden { pressure: 1e5 }).unwrap();
    for change in [&pressed, &back] {
        assert!((change.energy() - change.work()).abs() < 1e-12 * start.energy());
        close(
            change.end().pressure(),
            if change == &pressed { 4e5 } else { 1e5 },
            1e-12,
            "p",
        );
        assert!(change.entropy() > 0.0);
    }
    assert!(back.end().temperature() > 1.2 * start.temperature());
    // Plus chaud qu'une compression lente jusqu'à la même pression.
    assert!(pressed.end().temperature() > 300.0 * 4f64.powf(0.4 / 1.4));

    // Chauffé par un thermostat plus chaud que lui, le gaz crée de l'entropie ; un
    // thermostat plus froid ne peut pas le chauffer.
    let warmed = start.follow(T::Isochoric { temperature: 400.0 }).unwrap();
    assert!(warmed.entropy_created(400.0) > 0.0);
    assert!(warmed.entropy_created(300.0) < 0.0);
}

#[test]
fn ideal_cycles_have_their_known_efficiency() {
    let cold = liter();
    let hot = GasState::at_pressure(IdealGas::air(), 1e6, 900.0, 1e-4).unwrap();
    let g: f64 = 1.4;
    let (r, cut): (f64, f64) = (18.0, 2.0);
    let cycles = [
        ("Carnot", Cycle::carnot(hot, 3.0, 300.0), 2.0 / 3.0),
        (
            "Otto",
            Cycle::otto(cold, 8.0, 1800.0),
            1.0 - 8f64.powf(1.0 - g),
        ),
        (
            "Diesel",
            Cycle::diesel(cold, r, cut),
            1.0 - r.powf(1.0 - g) * (cut.powf(g) - 1.0) / (g * (cut - 1.0)),
        ),
        (
            "Brayton",
            Cycle::brayton(cold, 8.0, 1300.0),
            1.0 - 8f64.powf(1.0 / g - 1.0),
        ),
        (
            "Stirling",
            Cycle::stirling(hot, 3.0, 300.0, true),
            2.0 / 3.0,
        ),
        (
            "Stirling sans régénérateur",
            Cycle::stirling(hot, 3.0, 300.0, false),
            600.0 * 3f64.ln() / (900.0 * 3f64.ln() + 600.0 / (g - 1.0)),
        ),
    ];
    for (name, cycle, expected) in cycles {
        let cycle = cycle.unwrap();
        let (first, last) = (cycle.changes()[0], cycle.changes()[3]);
        close(
            last.end().temperature(),
            first.start().temperature(),
            1e-12,
            "retour",
        );
        close(last.end().volume(), first.start().volume(), 1e-12, "retour");
        let balance = cycle.balance();
        let efficiency = balance.engine().unwrap();
        close(efficiency, expected, 1e-11, name);
        let limits = cycle.thermostats().unwrap();
        let created = balance.check(&limits).unwrap();
        // L'entropie créée est exactement le travail perdu face à Carnot.
        let lost = (limits.best_engine() - efficiency) * balance.hot / limits.cold();
        assert!((created - lost).abs() < 1e-12, "{name}");
        if name == "Carnot" || name == "Stirling" {
            close(efficiency, limits.best_engine(), 1e-11, "limite");
        } else {
            assert!(
                efficiency < limits.best_engine() && created > 1e-3,
                "{name}"
            );
        }
    }
}

#[test]
fn a_reversed_carnot_cycle_is_the_best_refrigerator() {
    let hot = GasState::at_pressure(IdealGas::air(), 1e6, 310.0, 1e-4).unwrap();
    let engine = Cycle::carnot(hot, 2.0, 275.0).unwrap();
    let cooler = engine.reversed();
    let limits = cooler.thermostats().unwrap();
    close(limits.hot(), 310.0, 1e-12, "chaud");
    close(limits.cold(), 275.0, 1e-12, "froid");
    let balance = cooler.balance();
    assert!(balance.engine().is_none());
    let taken = balance.refrigerator().unwrap();
    close(taken, 275.0 / 35.0, 1e-10, "réfrigérateur");
    close(taken, limits.best_refrigerator(), 1e-10, "limite");
    let given = balance.heat_pump().unwrap();
    close(given, taken + 1.0, 1e-10, "pompe à chaleur");
    close(given, limits.best_heat_pump(), 1e-10, "limite");
    balance.check(&limits).unwrap();

    // Otto à l'envers rend sa chaleur dès 689 K et en prend jusqu'à 783 K : il ne refroidit
    // rien de plus froid que ce qu'il chauffe.
    let otto = Cycle::otto(liter(), 8.0, 1800.0).unwrap().reversed();
    assert!(otto.thermostats().is_err());
}

#[test]
fn impossible_machines_are_refused() {
    let limits = Thermostats::new(600.0, 300.0).unwrap();
    let check = |hot, cold, work| Balance { hot, cold, work }.check(&limits);
    // Mouvement perpétuel : du travail sans rien.
    assert!(matches!(check(0.0, 0.0, -10.0), Err(Violation::Energy(_))));
    assert!(matches!(
        check(f64::NAN, 0.0, 0.0),
        Err(Violation::Energy(_))
    ));
    // Toute la chaleur en travail, avec un seul thermostat (Kelvin).
    assert!(matches!(
        check(100.0, 0.0, -100.0),
        Err(Violation::Entropy(_))
    ));
    // La chaleur va seule du froid au chaud (Clausius).
    assert!(matches!(
        check(-100.0, 100.0, 0.0),
        Err(Violation::Entropy(_))
    ));
    // Un moteur à 51 % quand la limite est à 50 %.
    assert!(matches!(
        check(100.0, -49.0, -51.0),
        Err(Violation::Entropy(_))
    ));
    assert!(check(100.0, -50.0, -50.0).unwrap().abs() < 1e-12);
    // Le travail se change tout entier en chaleur, et la chaleur va seule au froid.
    close(
        check(0.0, -100.0, 100.0).unwrap(),
        1.0 / 3.0,
        1e-12,
        "frottement",
    );
    close(
        check(100.0, -100.0, 0.0).unwrap(),
        1.0 / 6.0,
        1e-12,
        "fuite",
    );
    assert!(Thermostats::new(300.0, 300.0).is_err());
}

#[test]
fn entropy_of_a_substance_matches_its_heat() {
    for substance in [
        Substance::water(),
        Substance::carbon_dioxide(),
        Substance::iron(),
    ] {
        for p in [500.0, ATMOSPHERE, 5e6] {
            let [from, to] = [0.5, 4.0].map(|k| k * substance.triple_point()[0]);
            let Ok([low, high]) = substance
                .energy(from, p)
                .and_then(|low| Ok([low, substance.energy(to, p)?]))
            else {
                continue;
            };
            // `ds = dh / T`, solide, liquide, gaz et changements d'état compris.
            let n = 20_000;
            let step = (high - low) / f64::from(n);
            let sum: f64 = (0..n)
                .map(|k| {
                    let middle = low + (f64::from(k) + 0.5) * step;
                    step / substance.equilibrium(middle, p).unwrap().temperature
                })
                .sum();
            let found =
                substance.entropy_of(high, p).unwrap() - substance.entropy_of(low, p).unwrap();
            close(found, sum, 1e-5, substance.name());
            let middle = 0.5 * (low + high);
            let entropy = substance.entropy_of(middle, p).unwrap();
            close(
                substance.energy_at_entropy(entropy, p).unwrap(),
                middle,
                1e-9,
                "inverse",
            );
        }
    }
}

#[test]
fn bodies_in_contact_share_their_heat_and_create_entropy() {
    let water = Substance::water();
    let at = |t: f64| water.energy(t, ATMOSPHERE).unwrap();
    // 1 kg à 20 °C et 3 kg à 60 °C : 50 °C.
    let warm = Contact::new(
        &[(water, 1.0, at(293.15)), (water, 3.0, at(333.15))],
        ATMOSPHERE,
    )
    .unwrap();
    close(warm.temperature, 323.15, 1e-9, "mélange");
    let expected = 4200.0 * ((323.15f64 / 293.15).ln() + 3.0 * (323.15f64 / 333.15).ln());
    close(warm.created, expected, 1e-6, "entropie créée");

    // 1 kg de glace à −10 °C dans 1 kg d'eau à 30 °C : la glace ne fond qu'en partie.
    let parts = [(water, 1.0, at(263.15)), (water, 1.0, at(303.15))];
    let cold = Contact::new(&parts, ATMOSPHERE).unwrap();
    close(cold.temperature, 273.15, 1e-5, "glace");
    let melted = water.equilibrium(cold.energies[0], ATMOSPHERE).unwrap();
    let share = (4200.0 * 30.0 - 2096.7 * 10.0) / 333.4e3;
    let liquid = water.equilibrium(cold.energies[1], ATMOSPHERE).unwrap();
    close(
        melted.liquid + liquid.liquid - 1.0,
        share,
        2e-3,
        "part fondue",
    );
    assert!(cold.created > 0.0);
    let kept: f64 = cold.energies.iter().sum();
    close(kept, parts[0].2 + parts[1].2, 1e-12, "énergie");

    // Deux corps à la même température n'échangent rien.
    let iron = Substance::iron();
    let same = Contact::new(
        &[
            (water, 1.0, at(300.0)),
            (iron, 2.0, iron.energy(300.0, ATMOSPHERE).unwrap()),
        ],
        ATMOSPHERE,
    )
    .unwrap();
    close(same.temperature, 300.0, 1e-9, "même température");
    assert!(same.created.abs() < 1e-6);
}

#[test]
fn a_steam_plant_matches_the_steam_tables() {
    // 3 MPa et 350 °C à la chaudière, 75 kPa au condenseur.
    let plant = SteamCycle::new(Substance::water(), 3e6, 75e3, 623.15).unwrap();
    let balance = plant.balance;
    close(balance.engine().unwrap(), 0.260, 0.015, "rendement");
    close(-balance.work, 712.8e3, 0.07, "travail de la turbine");
    close(balance.hot, 2728e3, 0.05, "chaleur de la chaudière");
    close(plant.dryness, 0.886, 0.05, "part de vapeur");
    let limits = Thermostats::new(623.15, 364.0).unwrap();
    assert!(balance.check(&limits).unwrap() > 0.0);
    assert!(SteamCycle::new(Substance::water(), 3e6, 75e3, 450.0).is_err());
}

#[test]
fn invalid_states_are_refused() {
    let air = IdealGas::air();
    assert!(matches!(
        IdealGas::new(0.029, 1.0),
        Err(ThermalError::InvalidInput(_))
    ));
    assert!(GasState::new(air, 1.0, 0.0, 1.0).is_err());
    assert!(liter().follow(T::Isothermal { volume: f64::NAN }).is_err());
    assert!(liter().follow(T::Sudden { pressure: -1.0 }).is_err());
    assert!(Cycle::otto(liter(), 8.0, 500.0).is_err());
    assert!(Cycle::diesel(liter(), 8.0, 9.0).is_err());
    assert!(Cycle::carnot(liter(), 2.0, 400.0).is_err());
    assert!(Contact::new(&[], ATMOSPHERE).is_err());
}
