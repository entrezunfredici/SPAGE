//! Solides, complexes et échanges d'électrons trouvés par le solveur à partir de la seule
//! table des composés. Tolérances : `.agents/validation/reference-cases.md`.

use physics_chemistry::{Change, Compound, Element, Solution};

const ROOM: f64 = 298.15;

fn near(got: f64, wanted: f64, gap: f64, what: &str) {
    println!("{what} : {got} pour {wanted}");
    assert!(
        (got - wanted).abs() <= gap,
        "{what} : {got} au lieu de {wanted}"
    );
}

fn litre(added: &[(Compound, f64)]) -> Solution {
    let mut water = Solution::new(1e-3, ROOM).unwrap().exchanging_electrons();
    water.pour(added).unwrap();
    water
}

/// Solide, ions qu'il donne, eau qu'il contient, produit de solubilité.
type Row = (Compound, [(Compound, f64); 2], f64, f64);

/// Produits de solubilité d'OpenStax, *Chemistry 2e*, annexe J, indépendants des tables NBS.
/// Les manuels diffèrent entre eux de plus d'un facteur 10 pour certains solides. Le sulfate de
/// baryum est laissé de côté : cette annexe donne 2,3e-8, les tables NBS et l'usage 1,1e-10.
#[test]
fn solids_match_another_table() {
    use Compound as C;
    let base = C::hydroxide;
    let table: [Row; 21] = [
        (
            C::barium_carbonate(),
            [(C::barium_ion(), 1.0), (C::carbonate(), 1.0)],
            0.0,
            1.6e-9,
        ),
        (
            C::barium_chromate(),
            [(C::barium_ion(), 1.0), (C::chromate(), 1.0)],
            0.0,
            8.5e-11,
        ),
        (
            C::calcium_hydroxide(),
            [(C::calcium_ion(), 1.0), (base(), 2.0)],
            0.0,
            1.3e-6,
        ),
        (
            C::gypsum(),
            [(C::calcium_ion(), 1.0), (C::sulfate(), 1.0)],
            2.0,
            6.1e-5,
        ),
        (
            C::calcium_fluoride(),
            [(C::calcium_ion(), 1.0), (C::fluoride(), 2.0)],
            0.0,
            4.0e-11,
        ),
        (
            C::cobalt_hydroxide(),
            [(C::cobalt_ion(), 1.0), (base(), 2.0)],
            0.0,
            2.5e-16,
        ),
        (
            C::ferrous_hydroxide(),
            [(C::ferrous_ion(), 1.0), (base(), 2.0)],
            0.0,
            1.8e-15,
        ),
        (
            C::ferrous_carbonate(),
            [(C::ferrous_ion(), 1.0), (C::carbonate(), 1.0)],
            0.0,
            2.1e-11,
        ),
        (
            C::ferric_hydroxide(),
            [(C::ferric_ion(), 1.0), (base(), 3.0)],
            0.0,
            4e-38,
        ),
        (
            C::lead_chloride(),
            [(C::lead_ion(), 1.0), (C::chloride(), 2.0)],
            0.0,
            1.6e-5,
        ),
        (
            C::lead_iodide(),
            [(C::lead_ion(), 1.0), (C::iodide(), 2.0)],
            0.0,
            1.4e-8,
        ),
        (
            C::lead_sulfate(),
            [(C::lead_ion(), 1.0), (C::sulfate(), 1.0)],
            0.0,
            1.3e-8,
        ),
        (
            C::magnesium_hydroxide(),
            [(C::magnesium_ion(), 1.0), (base(), 2.0)],
            0.0,
            8.9e-12,
        ),
        (
            C::manganese_hydroxide(),
            [(C::manganous_ion(), 1.0), (base(), 2.0)],
            0.0,
            2e-13,
        ),
        (
            C::manganese_carbonate(),
            [(C::manganous_ion(), 1.0), (C::carbonate(), 1.0)],
            0.0,
            8.8e-11,
        ),
        (
            C::nickel_hydroxide(),
            [(C::nickel_ion(), 1.0), (base(), 2.0)],
            0.0,
            1.6e-16,
        ),
        (
            C::silver_bromide(),
            [(C::silver_ion(), 1.0), (C::bromide(), 1.0)],
            0.0,
            5.0e-13,
        ),
        (
            C::silver_iodide(),
            [(C::silver_ion(), 1.0), (C::iodide(), 1.0)],
            0.0,
            1.5e-16,
        ),
        (
            C::silver_carbonate(),
            [(C::silver_ion(), 2.0), (C::carbonate(), 1.0)],
            0.0,
            8.1e-12,
        ),
        (
            C::silver_chromate(),
            [(C::silver_ion(), 2.0), (C::chromate(), 1.0)],
            0.0,
            9.0e-12,
        ),
        (
            C::zinc_carbonate(),
            [(C::zinc_ion(), 1.0), (C::carbonate(), 1.0)],
            0.0,
            2e-10,
        ),
    ];
    for (solid, ions, water, product) in table {
        let mut formed = ions.to_vec();
        if water > 0.0 {
            formed.push((C::water(), water));
        }
        let change = Change::new(&[(solid, 1.0)], &formed).unwrap();
        let found = change.ln_equilibrium_constant(ROOM) / 10f64.ln();
        near(found, product.log10(), 2.0, solid.name());
    }
}

/// Ce que montre une salle de travaux pratiques.
#[test]
fn known_mixtures_do_what_they_should() {
    use Compound as C;
    let soda = |n| [(C::sodium_ion(), n), (C::hydroxide(), n)];
    // Soude dans le sulfate de cuivre : un dépôt bleu.
    let mut blue = litre(&[(C::blue_vitriol(), 0.05)]);
    near(
        blue.concentration(C::copper_ion()),
        0.05,
        3e-3,
        "cuivre dissous",
    );
    blue.pour(&soda(0.1)).unwrap();
    near(
        blue.amount(C::copper_hydroxide()),
        0.05,
        1e-3,
        "hydroxyde de cuivre",
    );
    // Trop d'ammoniac dans le même sel : un bleu profond, sans dépôt.
    let mut deep = litre(&[(C::blue_vitriol(), 0.05)]);
    deep.pour(&[(C::ammonia(), 0.05)]).unwrap();
    assert!(deep.amount(C::copper_hydroxide()) > 0.02);
    deep.pour(&[(C::ammonia(), 1.95)]).unwrap();
    near(
        deep.amount(C::copper_ammine()),
        0.05,
        4e-3,
        "cuivre et ammoniac",
    );
    // Iodure et plomb : la pluie d'or.
    let gold = litre(&[
        (C::lead_ion(), 0.05),
        (C::nitrate(), 0.1),
        (C::potassium_iodide(), 0.1),
    ]);
    assert!(gold.amount(C::lead_iodide()) > 0.045);
    // L'hydroxyde d'aluminium se forme, puis se redissout dans trop de soude.
    let mut light = litre(&[(C::aluminium_ion(), 0.05)]);
    light.pour(&soda(0.15)).unwrap();
    near(
        light.amount(C::aluminium_hydroxide()),
        0.05,
        1e-3,
        "hydroxyde d'aluminium",
    );
    light.pour(&soda(0.5)).unwrap();
    near(light.amount(C::aluminate()), 0.05, 1e-3, "aluminate");
    // Un clou de fer dans le sulfate de cuivre.
    let nail = litre(&[(C::blue_vitriol(), 0.05), (C::iron(), 0.2)]);
    near(nail.amount(C::copper()), 0.05, 1e-9, "cuivre déposé");
    near(nail.amount(C::iron()), 0.15, 2e-3, "fer qui reste");
    // Le cuivre ne se dissout pas dans l'acide, le fer si.
    let acid = [(C::proton(), 0.2), (C::chloride(), 0.2)];
    let mut pot = litre(&acid);
    pot.pour(&[(C::copper(), 0.05)]).unwrap();
    near(pot.amount(C::copper()), 0.05, 1e-6, "cuivre intact");
    assert!(pot.gas_volume() < 1e-9);
    pot.pour(&[(C::iron(), 0.05)]).unwrap();
    near(pot.amount(C::hydrogen()), 0.05, 1e-3, "dihydrogène");
    // L'eau pure laisse le zinc, mais pas le sodium ; la soude attaque l'aluminium.
    for (metal, added, gas) in [
        (C::zinc(), 0.0, 0.0),
        (C::sodium(), 0.0, 0.05),
        (C::aluminium(), 0.0, 0.0),
        (C::aluminium(), 1.0, 0.15),
    ] {
        let mut basin = litre(&soda(added));
        basin.pour(&[(metal, 0.1)]).unwrap();
        near(basin.amount(C::hydrogen()), gas, 1e-6, metal.name());
    }
    // Permanganate et fer : 1 pour 5.
    let mut violet = litre(&[
        (C::ferrous_ion(), 0.05),
        (C::proton(), 0.4),
        (C::sulfate(), 0.25),
    ]);
    violet
        .pour(&[(C::potassium_permanganate(), 0.008)])
        .unwrap();
    near(violet.amount(C::ferric_ion()), 0.04, 1e-6, "fer oxydé");
    assert!(violet.concentration(C::permanganate()) < 1e-9);
    // Un acide dans l'eau de Javel libère du dichlore.
    let mut bleach = litre(&[
        (C::sodium_ion(), 0.1),
        (C::hypochlorite(), 0.05),
        (C::chloride(), 0.05),
    ]);
    assert_eq!(bleach.amount(C::chlorine()), 0.0);
    bleach
        .pour(&[(C::proton(), 0.1), (C::chloride(), 0.1)])
        .unwrap();
    assert!(bleach.amount(C::chlorine()) + bleach.amount(C::dissolved_chlorine()) > 0.03);
    // L'acide chasse l'odeur d'œuf pourri d'un sulfure ; un dixième de mole reste dissous.
    let egg = litre(&[
        (C::ferrous_sulfide(), 0.3),
        (C::proton(), 0.8),
        (C::chloride(), 0.8),
    ]);
    near(egg.amount(C::hydrogen_sulfide()), 0.2, 0.01, "H2S");
}

/// Chaleurs de dissolution, en kJ/mol, écrites dans les tables NBS elles-mêmes pour une
/// dilution infinie : soude −44,51, nitrate d'ammonium +25,69.
#[test]
fn salts_warm_or_cool_the_water() {
    for (salt, heat) in [
        (Compound::sodium_hydroxide(), 44.505),
        (Compound::ammonium_nitrate(), -25.69),
        (Compound::sodium_chloride(), -3.883),
        (Compound::potassium_nitrate(), -34.89),
    ] {
        let beaker = litre(&[(salt, 0.1)]);
        near(beaker.heat() / 100.0, heat, 0.05, salt.name());
        assert_eq!(beaker.amount(salt), 0.0);
    }
}

/// Mélanges deux à deux : le solveur aboutit toujours et garde chaque atome et la charge.
#[test]
fn every_pair_settles_and_keeps_its_atoms() {
    let shelf: Vec<Compound> = (Compound::ALL.iter().copied())
        .filter(|c| c.charge() == 0 && c.name() != "H2O" && c.name() != "H2O(g)")
        .filter(|c| !["FePO4", "LiFePO4", "C6", "LiC6"].contains(&c.name()))
        .collect();
    let elements = [
        Element::Copper,
        Element::Iron,
        Element::Silver,
        Element::Lead,
        Element::Carbon,
        Element::Nitrogen,
        Element::Sulfur,
        Element::Chlorine,
        Element::Iodine,
        Element::Manganese,
        Element::Phosphorus,
        Element::Aluminium,
    ];
    let count = shelf.len();
    println!("{count} composés neutres");
    let work = |rank: usize| {
        let mut failed = Vec::new();
        for (i, a) in shelf.iter().enumerate() {
            for (j, b) in shelf.iter().enumerate().skip(i + 1) {
                if (i + j) % 4 != rank {
                    continue;
                }
                let poured = [(*a, 0.05), (*b, 0.03)];
                let mut beaker = Solution::new(1e-3, ROOM).unwrap().exchanging_electrons();
                if beaker.pour(&poured).is_err() {
                    failed.push(format!("{} + {}", a.name(), b.name()));
                    continue;
                }
                let all: Vec<_> = beaker.contents().collect();
                for e in elements {
                    let sum = |held: &[(Compound, f64)]| -> f64 {
                        held.iter().map(|(c, n)| n * f64::from(c.atoms(e))).sum()
                    };
                    let gap = (sum(&all) - sum(&poured)).abs();
                    assert!(gap < 1e-9, "{e:?} dans {} + {} : {gap}", a.name(), b.name());
                }
                let charge: f64 = all.iter().map(|(c, n)| n * f64::from(c.charge())).sum();
                assert!(charge.abs() < 1e-9, "charge {charge}");
            }
        }
        failed
    };
    let failed: Vec<String> = std::thread::scope(|scope| {
        let work = &work;
        let runs: Vec<_> = (0..4).map(|k| scope.spawn(move || work(k))).collect();
        runs.into_iter().flat_map(|r| r.join().unwrap()).collect()
    });
    assert!(failed.is_empty(), "{} : {failed:?}", failed.len());
}
