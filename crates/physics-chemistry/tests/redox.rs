//! Oxydoréduction, piles et métaux alcalins dans l'eau.
//! Tolérances : `.agents/validation/reference-cases.md`.

use physics_chemistry::{
    AlkaliMetal, Cell, ChemistryError, Circuit, Compound, Couple, Element, FARADAY, GAS_CONSTANT,
    Half, MetalInWater, Pole, Reaction, Redox, Species,
};

const ROOM: f64 = 298.15;

fn close(got: f64, wanted: f64, share: f64, what: &str) {
    println!("{what} : {got} pour {wanted}");
    assert!(
        (got / wanted - 1.0).abs() <= share,
        "{what} : {got} au lieu de {wanted}"
    );
}

fn couple(oxidized: Compound, reduced: Compound) -> Couple {
    Couple::new(oxidized, reduced).unwrap()
}

fn zinc() -> Couple {
    couple(Compound::zinc_ion(), Compound::zinc())
}

fn copper() -> Couple {
    couple(Compound::copper_ion(), Compound::copper())
}

fn silver() -> Couple {
    couple(Compound::silver_ion(), Compound::silver())
}

/// Demi-pile de métal : 0,1 L à `strength` mol/L et `metal` mol d'électrode.
fn half(couple: Couple, strength: f64, metal: f64) -> Half {
    let amounts = [
        (couple.oxidized(), 0.1 * strength),
        (couple.reduced(), metal),
    ];
    Half::new(couple, 1e-4, &amounts).unwrap()
}

fn daniell(metal: f64) -> Cell {
    Cell::new(
        half(copper(), 0.5, metal),
        half(zinc(), 0.5, metal),
        1.0,
        ROOM,
    )
    .unwrap()
}

#[test]
fn oxidation_numbers_follow_the_usual_rules() {
    let of = |c: Compound, e| c.oxidation_number(e);
    assert_eq!(of(Compound::permanganate(), Element::Manganese), Some(7.0));
    assert_eq!(of(Compound::permanganate(), Element::Oxygen), Some(-2.0));
    assert_eq!(of(Compound::peroxide(), Element::Oxygen), Some(-1.0));
    assert_eq!(of(Compound::water(), Element::Oxygen), Some(-2.0));
    assert_eq!(of(Compound::hydroxide(), Element::Oxygen), Some(-2.0));
    assert_eq!(of(Compound::oxygen(), Element::Oxygen), Some(0.0));
    assert_eq!(of(Compound::ferric_ion(), Element::Iron), Some(3.0));
    assert_eq!(of(Compound::iron(), Element::Copper), None);
    // Une combustion est une oxydoréduction : le carbone du méthane passe de −4 à +4.
    let carbon = |s: Species| s.oxidation_number(Element::Carbon);
    assert_eq!(carbon(Species::methane()), Some(-4.0));
    assert_eq!(carbon(Species::carbon_monoxide()), Some(2.0));
    assert_eq!(carbon(Species::carbon_dioxide()), Some(4.0));
}

#[test]
fn reactions_balance_atoms_charge_and_electrons() {
    let couples = [
        zinc(),
        copper(),
        silver(),
        couple(Compound::ferric_ion(), Compound::ferrous_ion()),
        couple(Compound::ferrous_ion(), Compound::iron()),
        couple(Compound::aluminium_ion(), Compound::aluminium()),
        couple(Compound::permanganate(), Compound::manganous_ion()),
        couple(Compound::oxygen(), Compound::water()),
        couple(Compound::oxygen(), Compound::peroxide()),
        couple(Compound::peroxide(), Compound::water()),
        couple(Compound::proton(), Compound::hydrogen()),
        couple(Compound::chlorine(), Compound::chloride()),
    ];
    let elements = [
        Element::Hydrogen,
        Element::Oxygen,
        Element::Chlorine,
        Element::Aluminium,
        Element::Manganese,
        Element::Iron,
        Element::Copper,
        Element::Zinc,
        Element::Silver,
    ];
    for gains in &couples {
        for loses in &couples {
            let Ok(acid) = Redox::new(gains, loses) else {
                assert_eq!(gains, loses);
                continue;
            };
            for reaction in [acid.clone(), acid.in_base()] {
                let sum = |of: &dyn Fn(&Compound) -> f64| -> f64 {
                    reaction.terms().iter().map(|(c, n)| n * of(c)).sum()
                };
                assert_eq!(sum(&|c| f64::from(c.charge())), 0.0, "{reaction:?}");
                for e in elements {
                    assert_eq!(sum(&|c| f64::from(c.atoms(e))), 0.0, "{reaction:?}");
                }
            }
        }
    }
    let permanganate = &couples[6];
    assert_eq!(permanganate.electrons(), 5);
    let iron = Redox::new(permanganate, &couples[3]).unwrap();
    assert_eq!(
        iron.equation(),
        "MnO4- + 8 H+ + 5 Fe2+ -> Mn2+ + 4 H2O + 5 Fe3+"
    );
    assert_eq!(
        Couple::new(Compound::copper_ion(), Compound::zinc()),
        Err(ChemistryError::Unbalanced)
    );
    assert!(Couple::new(Compound::copper(), Compound::copper_ion()).is_err());
}

/// Potentiels de la table d'OpenStax, *Chemistry 2e*, annexe L, en V. Pour le fer, les deux
/// tables diffèrent de 38 mV.
#[test]
fn standard_potentials_agree_with_another_table() {
    let cases = [
        (Compound::lithium_ion(), Compound::lithium(), -3.04, 0.01),
        (Compound::sodium_ion(), Compound::sodium(), -2.71, 0.01),
        (
            Compound::magnesium_ion(),
            Compound::magnesium(),
            -2.372,
            0.02,
        ),
        (
            Compound::aluminium_ion(),
            Compound::aluminium(),
            -1.662,
            0.02,
        ),
        (Compound::zinc_ion(), Compound::zinc(), -0.7618, 0.002),
        (Compound::ferrous_ion(), Compound::iron(), -0.447, 0.04),
        (Compound::proton(), Compound::hydrogen(), 0.0, 1e-12),
        (Compound::copper_ion(), Compound::copper(), 0.34, 0.002),
        (
            Compound::ferric_ion(),
            Compound::ferrous_ion(),
            0.771,
            0.003,
        ),
        (Compound::silver_ion(), Compound::silver(), 0.7996, 0.001),
        (Compound::oxygen(), Compound::water(), 1.229, 0.001),
        (Compound::chlorine(), Compound::chloride(), 1.35827, 0.003),
        (
            Compound::permanganate(),
            Compound::manganous_ion(),
            1.507,
            0.006,
        ),
        (Compound::peroxide(), Compound::water(), 1.776, 0.015),
    ];
    for (oxidized, reduced, wanted, gap) in cases {
        let got = couple(oxidized, reduced).standard_potential(ROOM);
        println!("{} : {got:.4} V pour {wanted}", oxidized.name());
        assert!((got - wanted).abs() <= gap, "{} : {got}", oxidized.name());
    }
}

/// L'énergie de `H₂ + ½ O₂ → H₂O` déduite des ions doit être celle des gaz, une fois l'eau
/// condensée à sa pression de vapeur (3 169 Pa à 25 °C).
#[test]
fn a_fuel_cell_agrees_with_the_gas_data() {
    let water = couple(Compound::oxygen(), Compound::water());
    let hydrogen = couple(Compound::proton(), Compound::hydrogen());
    let cell = Redox::new(&water, &hydrogen).unwrap();
    assert_eq!(cell.equation(), "O2 + 2 H2 -> 2 H2O");
    let burning = Reaction::combustion(Species::hydrogen()).unwrap();
    let vapour: f64 = 3169.0 / 101_325.0;
    let ln = burning.equilibrium_constant(ROOM).ln() - vapour.ln();
    close(cell.ln_equilibrium_constant(ROOM) / 2.0, ln, 1e-3, "ln K");
}

/// Loi de Nernst écrite à la main : 59,16 mV par unité de pH et par électron.
#[test]
fn potentials_follow_concentrations() {
    let hydrogen = couple(Compound::proton(), Compound::hydrogen());
    close(
        hydrogen.potential(ROOM, |_| 1e-7),
        -7.0 * 0.059_16,
        1e-4,
        "pH 7",
    );
    // En milieu basique, la tension de `2 Na + 2 H₂O` est celle d'une eau à pH 14.
    let sodium = couple(Compound::sodium_ion(), Compound::sodium());
    let basic = Redox::new(&hydrogen, &sodium).unwrap().in_base();
    let nernst = hydrogen.potential(ROOM, |_| 1e-14) - sodium.standard_potential(ROOM);
    close(basic.voltage(ROOM), nernst, 1e-3, "sodium et eau, V");
}

/// Un coulomb dépose 1,118 mg d'argent : l'ancienne définition de l'ampère.
#[test]
fn a_coulomb_deposits_the_silver_of_the_old_ampere() {
    let mut cell = Cell::new(
        half(silver(), 1.0, 1.0),
        half(copper(), 1.0, 1.0),
        1.0,
        ROOM,
    )
    .unwrap();
    let before = cell.amount(Pole::Positive, Compound::silver());
    cell.connect(Circuit::Load(10.0)).unwrap();
    cell.advance(600.0).unwrap();
    let gained = cell.amount(Pole::Positive, Compound::silver()) - before;
    let mass = gained * Compound::silver().molar_mass();
    close(mass / cell.charge(), 1.118e-6, 1e-4, "argent, kg/C");
}

/// Durée de décharge : `t = ∫ F dx / I(x)`, calculée à part avec la loi de Nernst.
#[test]
fn a_daniell_cell_discharges_in_the_exact_time() {
    let mut cell = daniell(1.0);
    let volts = |x: f64| {
        let standard = copper().standard_potential(ROOM) - zinc().standard_potential(ROOM);
        let [gone, made] = [0.05 - 0.5 * x, 0.05 + 0.5 * x];
        standard - GAS_CONSTANT * ROOM / (2.0 * FARADAY) * (made / gone).ln()
    };
    close(cell.voltage(), volts(0.0), 1e-12, "tension, V");
    let (last, slices) = (0.0999, 200_000);
    let width = last / f64::from(slices);
    let exact: f64 = (0..slices)
        .map(|i| FARADAY * width * 11.0 / volts((f64::from(i) + 0.5) * width))
        .sum();
    cell.connect(Circuit::Load(10.0)).unwrap();
    cell.advance(exact).unwrap();
    close(cell.charge() / FARADAY, last, 1e-6, "moles d'électrons");
    close(cell.terminal_voltage(), 10.0 * cell.current(), 1e-9, "Ohm");
}

/// Court-circuit jusqu'au bout : la loi d'action de masse est atteinte, à 1e-37 mol/L près
/// du vide, et toute l'enthalpie part en chaleur.
#[test]
fn a_dead_cell_is_at_equilibrium() {
    let mut cell = daniell(1.0);
    cell.connect(Circuit::Load(0.0)).unwrap();
    cell.advance(1e7).unwrap();
    assert!(cell.voltage().abs() < 1e-6, "{} V", cell.voltage());
    let quotient = cell.amount(Pole::Negative, Compound::zinc_ion())
        / cell.amount(Pole::Positive, Compound::copper_ion());
    let reaction = Redox::new(&copper(), &zinc()).unwrap();
    assert_eq!(reaction.equation(), "Cu2+ + Zn -> Cu + Zn2+");
    close(
        quotient.ln(),
        reaction.ln_equilibrium_constant(ROOM),
        1e-6,
        "ln K",
    );
    assert_eq!(cell.work(), 0.0);
    close(cell.heat(), 0.05 * reaction.heat(), 1e-9, "chaleur, J");
    assert!(cell.lost() > 0.0);
}

/// Deux solutions presque égales s'égalisent en `exp(−t/τ)`, `τ = 2 F² V c r / (R T)`.
#[test]
fn a_concentration_cell_relaxes_exponentially() {
    let mut cell = Cell::new(
        half(copper(), 0.5005, 1.0),
        half(copper(), 0.4995, 1.0),
        2.0,
        ROOM,
    )
    .unwrap();
    cell.connect(Circuit::Load(0.0)).unwrap();
    let start = cell.voltage();
    let time = 2.0 * FARADAY * FARADAY * 0.05 * 2.0 / (GAS_CONSTANT * ROOM);
    cell.advance(time).unwrap();
    close(cell.voltage() / start, (-1.0f64).exp(), 1e-4, "tension");
}

/// Recharger coûte plus que la pile n'a donné : la différence chauffe la résistance interne.
#[test]
fn recharging_costs_more_than_the_cell_gave() {
    let mut cell = daniell(1.0);
    cell.connect(Circuit::Load(5.0)).unwrap();
    cell.advance(20_000.0).unwrap();
    let (given, charge) = (cell.work(), cell.charge());
    assert!(given > 0.0 && charge > 0.0);
    cell.connect(Circuit::Source(1.6)).unwrap();
    while cell.charge() > 1e-3 * charge {
        cell.advance(50.0).unwrap();
        assert!(cell.time() < 1e6);
    }
    cell.connect(Circuit::Source(cell.voltage())).unwrap();
    println!("donné {given} J, bilan {} J", cell.work());
    assert!(cell.current().abs() < 1e-12);
    assert!(cell.work() < 0.0);
    // Près du départ, l'énergie libérée est la tension fois la charge qui reste débitée.
    let left = cell.charge();
    assert!(left.abs() < 0.01 * charge);
    close(cell.lost() + cell.work(), 1.1015 * left, 1e-3, "reste, J");
    let enthalpy = Redox::new(&copper(), &zinc()).unwrap().heat() / (2.0 * FARADAY);
    close(
        cell.heat(),
        enthalpy * left - cell.work(),
        1e-9,
        "chaleur, J",
    );
}

/// Une électrode mangée arrête la pile ; la recharger la fait revenir.
#[test]
fn an_eaten_electrode_stops_the_cell() {
    let mut cell = daniell(0.01);
    cell.connect(Circuit::Load(1.0)).unwrap();
    cell.advance(1e5).unwrap();
    assert_eq!(cell.amount(Pole::Negative, Compound::zinc()), 0.0);
    assert_eq!(cell.current(), 0.0);
    close(cell.charge(), 0.02 * FARADAY, 1e-12, "charge, C");
    cell.connect(Circuit::Source(2.0)).unwrap();
    assert!(cell.current() < 0.0);
    cell.advance(100.0).unwrap();
    assert!(cell.amount(Pole::Negative, Compound::zinc()) > 0.0);
}

#[test]
fn a_cell_refuses_what_it_cannot_describe() {
    let missing = Half::new(copper(), 1e-4, &[(Compound::copper(), 1.0)]);
    assert!(missing.is_err());
    let empty = [(Compound::copper(), 1.0), (Compound::copper_ion(), 0.0)];
    assert!(Half::new(copper(), 1e-4, &empty).is_err());
    let foreign = [
        (Compound::copper(), 1.0),
        (Compound::copper_ion(), 1.0),
        (Compound::zinc(), 1.0),
    ];
    assert!(Half::new(copper(), 1e-4, &foreign).is_err());
    assert!(daniell(1.0).connect(Circuit::Load(-1.0)).is_err());
    assert!(daniell(1.0).advance(0.0).is_err());
}

/// Dihydrogène mesuré par Sivan (*Chem 13 News*, 2015) : 0,441 g de sodium en donnent
/// 0,0096 mol. Enthalpies NBS : 184,3 et 222,7 kJ par mole de métal.
#[test]
fn alkali_metals_give_hydrogen_and_heat() {
    let sodium = AlkaliMetal::Sodium.reaction();
    assert_eq!(sodium.equation(), "2 Na + 2 H2O -> H2 + 2 Na+ + 2 OH-");
    close(sodium.heat() / 2.0, 184.28e3, 1e-4, "sodium, J/mol");
    close(
        AlkaliMetal::Lithium.reaction().heat() / 2.0,
        222.65e3,
        1e-4,
        "lithium, J/mol",
    );
    let mut drop = MetalInWater::new(AlkaliMetal::Sodium, 0.441e-3, 0.1, 293.15).unwrap();
    drop.advance(1e4).unwrap();
    assert_eq!(drop.radius(), 0.0);
    close(drop.hydrogen(), 0.0096, 2e-3, "dihydrogène, mol");
    close(
        0.1 * 4180.0 * (drop.water_temperature() - 293.15),
        drop.heat(),
        1e-9,
        "chaleur, J",
    );
}

/// Vitesses d'Ashworth (mol/(m²·s)), relevées dans la thèse de L. David (Aix-Marseille, 2019) ;
/// une bille de 0,1 g dure environ 30 s dans l'eau à 20 °C (essai scolaire).
#[test]
fn sodium_burns_away_at_the_measured_speed() {
    for (celsius, rate) in [
        (20.0, 4.73),
        (30.0, 6.18),
        (40.0, 8.96),
        (50.0, 14.12),
        (60.0, 24.55),
    ] {
        let got = AlkaliMetal::Sodium.rate(celsius + 273.15, 0.0);
        close(got, rate, 0.13, "vitesse");
    }
    let mut drop = MetalInWater::new(AlkaliMetal::Sodium, 1e-4, 1.0, 293.15).unwrap();
    // Eau presque à température constante : le rayon baisse à vitesse constante.
    let speed = AlkaliMetal::Sodium.rate(293.15, 0.0) * 22.99e-3 / 927.0;
    let start = drop.radius();
    drop.advance(10.0).unwrap();
    close(start - drop.radius(), 10.0 * speed, 5e-3, "recul, m");
    while drop.radius() > 0.0 {
        drop.advance(0.1).unwrap();
    }
    close(drop.time(), 30.0, 0.2, "durée, s");
}

#[test]
fn only_sodium_in_warm_water_explodes() {
    let delay = |metal: AlkaliMetal, celsius: f64| metal.explosion_delay(celsius + 273.15);
    assert_eq!(delay(AlkaliMetal::Lithium, 60.0), None);
    assert_eq!(delay(AlkaliMetal::Sodium, 20.0), None);
    let [warm, hot] = [35.0, 60.0].map(|t| delay(AlkaliMetal::Sodium, t).unwrap());
    assert!(warm > hot && hot > 0.0);
    // Le lithium, plus énergique au kilogramme, est pourtant bien plus lent.
    let rate = |metal: AlkaliMetal| metal.rate(293.15, 0.0);
    assert!(rate(AlkaliMetal::Lithium) < 0.1 * rate(AlkaliMetal::Sodium));
    // Il s'arrête quand l'hydroxyde sature l'eau.
    assert_eq!(AlkaliMetal::Lithium.rate(293.15, 5.5), 0.0);
}
