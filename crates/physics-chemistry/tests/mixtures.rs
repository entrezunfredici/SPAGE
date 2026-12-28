//! Acides, bases, précipités, gaz, batteries, corrosion et métaux qui brûlent.
//! Tolérances : `.agents/validation/reference-cases.md`.

use physics_chemistry::{
    AlkaliMetal, Atmosphere, Bath, Cell, Change, ChemistryError, Circuit, Compound, Corroding,
    Couple, Dissolving, Element, Half, MetalFire, Pole, Redox, Solution, phosphate_fade,
};

const ROOM: f64 = 298.15;

fn near(got: f64, wanted: f64, gap: f64, what: &str) {
    println!("{what} : {got} pour {wanted}");
    assert!(
        (got - wanted).abs() <= gap,
        "{what} : {got} au lieu de {wanted}"
    );
}

fn litre(added: &[(Compound, f64)]) -> Solution {
    let mut water = Solution::new(1e-3, ROOM).unwrap();
    water.pour(added).unwrap();
    water
}

/// pKa des manuels : 4,76 (acétique), 9,25 (ammonium), 6,35 et 10,33 (carbonique) ;
/// produits de solubilité 9,75 (AgCl) et 8,48 (calcite, où les tables NBS donnent 8,30).
#[test]
fn constants_match_textbooks() {
    let pure = Solution::new(1e-3, ROOM).unwrap();
    near(pure.ph(), 7.0, 0.01, "eau pure");
    let p = |consumed: Compound, formed: [Compound; 2], water: bool| {
        let mut left = vec![(consumed, 1.0)];
        if water {
            left.push((Compound::water(), 1.0));
        }
        let change = Change::new(&left, &formed.map(|c| (c, 1.0))).unwrap();
        -change.ln_equilibrium_constant(ROOM) / 10f64.ln()
    };
    let h = Compound::proton();
    near(
        p(Compound::acetic_acid(), [h, Compound::acetate()], false),
        4.76,
        0.01,
        "acétique",
    );
    near(
        p(Compound::ammonium(), [h, Compound::ammonia()], false),
        9.25,
        0.01,
        "ammonium",
    );
    near(
        p(
            Compound::dissolved_carbon_dioxide(),
            [h, Compound::bicarbonate()],
            true,
        ),
        6.35,
        0.02,
        "CO2",
    );
    near(
        p(Compound::bicarbonate(), [h, Compound::carbonate()], false),
        10.33,
        0.02,
        "HCO3-",
    );
    near(
        p(
            Compound::silver_chloride(),
            [Compound::silver_ion(), Compound::chloride()],
            false,
        ),
        9.75,
        0.02,
        "AgCl",
    );
    near(
        p(
            Compound::calcite(),
            [Compound::calcium_ion(), Compound::carbonate()],
            false,
        ),
        8.48,
        0.2,
        "calcite",
    );
}

/// Acide fort versé dans une base forte : pH exact `asinh`, saut à l'équivalence, et 55,8 kJ
/// par mole neutralisée.
#[test]
fn a_strong_acid_neutralizes_a_strong_base() {
    let soda = [(Compound::sodium_ion(), 0.1), (Compound::hydroxide(), 0.1)];
    for acid in [0.0, 0.05, 0.0999, 0.1, 0.1001, 0.2] {
        let mut beaker = litre(&soda);
        beaker
            .pour(&[(Compound::proton(), acid), (Compound::chloride(), acid)])
            .unwrap();
        let ln = Change::new(
            &[(Compound::water(), 1.0)],
            &[(Compound::proton(), 1.0), (Compound::hydroxide(), 1.0)],
        )
        .unwrap()
        .ln_equilibrium_constant(ROOM);
        let excess: f64 = acid - 0.1;
        // h − K/h = excès.
        let root = (0.5 * ln).exp();
        let exact = -(root.ln() + (0.5 * excess / root).asinh()) / 10f64.ln();
        near(beaker.ph(), exact, 1e-6, "pH");
        near(beaker.heat(), 55.836e3 * acid.min(0.1), 0.2, "chaleur, J");
    }
}

/// Vinaigre dilué : `h² / (c − h) = Ka`.
#[test]
fn a_weak_acid_is_partly_split() {
    let beaker = litre(&[(Compound::acetic_acid(), 0.1)]);
    near(beaker.ph(), 2.88, 0.01, "pH de l'acide acétique");
    let buffer = litre(&[(Compound::acetic_acid(), 0.1), (Compound::acetate(), 0.1)]);
    near(buffer.ph(), 4.76, 0.01, "tampon");
    let ammonia = litre(&[(Compound::ammonia(), 0.1)]);
    near(ammonia.ph(), 11.12, 0.02, "ammoniaque");
}

#[test]
fn silver_and_chloride_make_a_solid() {
    let mut beaker = litre(&[(Compound::silver_ion(), 0.01)]);
    beaker.pour(&[(Compound::chloride(), 0.01)]).unwrap();
    // Il reste la racine du produit de solubilité.
    near(
        beaker.concentration(Compound::silver_ion()).log10(),
        -4.875,
        0.01,
        "argent",
    );
    near(
        beaker.amount(Compound::silver_chloride()),
        0.01,
        2e-5,
        "précipité",
    );
    // Un excès de sel en chasse encore.
    beaker.pour(&[(Compound::chloride(), 0.1)]).unwrap();
    assert!(beaker.concentration(Compound::silver_ion()) < 3e-9);
}

/// Assez d'acide dissout la craie ; le gaz recueilli fait le compte du carbone.
#[test]
fn vinegar_dissolves_chalk_and_frees_gas() {
    let mut beaker = litre(&[(Compound::acetic_acid(), 1.0)]);
    beaker.pour(&[(Compound::calcite(), 0.1)]).unwrap();
    assert_eq!(beaker.amount(Compound::calcite()), 0.0);
    let gas = beaker.amount(Compound::carbon_dioxide());
    let dissolved = beaker.amount(Compound::dissolved_carbon_dioxide());
    near(dissolved, 0.034, 0.001, "CO2 dissous sous 1 bar");
    let ions = beaker.amount(Compound::bicarbonate()) + beaker.amount(Compound::carbonate());
    near(gas + dissolved + ions, 0.1, 1e-9, "carbone");
    near(beaker.gas_volume(), gas * 0.024_79, 1e-6, "gaz, m³");
    let charge = 2.0 * beaker.amount(Compound::calcium_ion()) + beaker.amount(Compound::proton())
        - beaker.amount(Compound::acetate())
        - beaker.amount(Compound::bicarbonate())
        - 2.0 * beaker.amount(Compound::carbonate())
        - beaker.amount(Compound::hydroxide());
    assert!(charge.abs() < 1e-9, "{charge}");
    // Trop de craie : il en reste.
    beaker.pour(&[(Compound::calcite(), 1.0)]).unwrap();
    assert!(beaker.amount(Compound::calcite()) > 0.4);
}

/// Une oxydoréduction ajoutée se fait en même temps que le reste.
#[test]
fn zinc_dissolves_in_acid_and_takes_copper_out() {
    let hydrogen = Couple::new(Compound::proton(), Compound::hydrogen()).unwrap();
    let zinc = Couple::new(Compound::zinc_ion(), Compound::zinc()).unwrap();
    let copper = Couple::new(Compound::copper_ion(), Compound::copper()).unwrap();
    let mut beaker = Solution::new(1e-3, ROOM)
        .unwrap()
        .with_change(Redox::new(&hydrogen, &zinc).unwrap().change())
        .with_change(Redox::new(&copper, &zinc).unwrap().change());
    beaker
        .pour(&[
            (Compound::proton(), 0.2),
            (Compound::copper_ion(), 0.05),
            (Compound::zinc(), 0.1),
        ])
        .unwrap();
    near(beaker.amount(Compound::copper()), 0.05, 1e-9, "cuivre");
    near(
        beaker.amount(Compound::hydrogen()),
        0.05,
        1e-9,
        "dihydrogène",
    );
    assert_eq!(beaker.amount(Compound::zinc()), 0.0);
}

/// Fer dans la soude : la rouille fraîche se dépose presque toute.
#[test]
fn iron_ions_become_rust_in_a_base() {
    let mut beaker = litre(&[(Compound::ferric_ion(), 0.01)]);
    assert!(beaker.ph() < 3.0, "{}", beaker.ph());
    beaker.pour(&[(Compound::hydroxide(), 0.04)]).unwrap();
    near(
        beaker.amount(Compound::ferric_hydroxide()),
        0.01,
        1e-12,
        "rouille",
    );
}

#[test]
fn changes_must_balance() {
    let bad = Change::new(
        &[(Compound::silver_ion(), 1.0)],
        &[(Compound::silver(), 1.0)],
    );
    assert_eq!(bad, Err(ChemistryError::Unbalanced));
    assert!(litre(&[]).pour(&[(Compound::proton(), -1.0)]).is_err());
}

/// Chaleurs de combustion (kJ/mol de métal) et aluminothermie, 851,5 kJ.
#[test]
fn metals_burn_with_the_heat_of_their_oxides() {
    for (metal, heat) in [
        (Compound::magnesium(), 601.7),
        (Compound::aluminium(), 837.85),
        (Compound::iron(), 412.1),
        (Compound::zinc(), 348.28),
        (Compound::lithium(), 298.97),
        (Compound::sodium(), 255.435),
    ] {
        let burning = Change::burning(metal).unwrap();
        near(1e-3 * burning.heat(), heat, 1e-6, metal.name());
    }
    assert!(Change::burning(Compound::silver()).is_none());
    let thermite = Change::new(
        &[
            (Compound::aluminium(), 2.0),
            (Compound::ferric_oxide(), 1.0),
        ],
        &[(Compound::iron(), 2.0), (Compound::aluminium_oxide(), 1.0)],
    )
    .unwrap();
    near(1e-3 * thermite.heat(), 851.5, 0.1, "aluminothermie");
}

/// Un élément de batterie au plomb donne 2,04 V ; il se vide puis se recharge.
#[test]
fn a_lead_battery_works_both_ways() {
    let sulfate = Compound::sulfate();
    let positive =
        Couple::with_ion(Compound::lead_dioxide(), Compound::lead_sulfate(), sulfate).unwrap();
    let negative = Couple::with_ion(Compound::lead_sulfate(), Compound::lead(), sulfate).unwrap();
    let whole = Redox::new(&positive, &negative).unwrap();
    assert_eq!(whole.electrons(), 2);
    near(whole.voltage(ROOM), 2.04, 0.01, "plomb, V");
    let mut cell = Cell::new(
        Half::new(
            positive,
            1e-4,
            &[
                (Compound::lead_dioxide(), 0.1),
                (Compound::lead_sulfate(), 0.01),
                (sulfate, 0.45),
                (Compound::proton(), 0.9),
            ],
        )
        .unwrap(),
        Half::new(
            negative,
            1e-4,
            &[
                (Compound::lead(), 0.1),
                (Compound::lead_sulfate(), 0.01),
                (sulfate, 0.45),
            ],
        )
        .unwrap(),
        0.1,
        ROOM,
    )
    .unwrap();
    let full = cell.voltage();
    cell.connect(Circuit::Load(2.0)).unwrap();
    cell.advance(1e5).unwrap();
    assert_eq!(cell.amount(Pole::Negative, Compound::lead()), 0.0);
    assert!(cell.work() > 0.0 && cell.voltage() < full);
    cell.connect(Circuit::Source(2.4)).unwrap();
    cell.advance(1e5).unwrap();
    assert!(cell.amount(Pole::Negative, Compound::lead()) > 0.1);
    assert!(cell.work() < 0.0);
}

/// Batterie lithium-fer-phosphate : palier de 3,3 V, quelle que soit la charge.
#[test]
fn a_lithium_battery_keeps_its_voltage() {
    let ion = Compound::lithium_ion();
    let positive = Couple::with_ion(
        Compound::iron_phosphate(),
        Compound::lithium_iron_phosphate(),
        ion,
    )
    .unwrap();
    let negative =
        Couple::with_ion(Compound::graphite(), Compound::lithiated_graphite(), ion).unwrap();
    assert_eq!(
        Redox::new(&positive, &negative).unwrap().equation(),
        "FePO4 + LiC6 -> LiFePO4 + C6"
    );
    let state = Compound::iron_phosphate().oxidation_number(Element::Iron);
    assert_eq!(state, Some(3.0));
    let state = Compound::lithium_iron_phosphate().oxidation_number(Element::Iron);
    assert_eq!(state, Some(2.0));
    let half = |couple: Couple, full: Compound, empty: Compound| {
        Half::new(couple, 1e-4, &[(full, 0.1), (empty, 0.0), (ion, 0.1)]).unwrap()
    };
    let mut cell = Cell::new(
        half(
            positive,
            Compound::iron_phosphate(),
            Compound::lithium_iron_phosphate(),
        ),
        half(
            negative,
            Compound::lithiated_graphite(),
            Compound::graphite(),
        ),
        0.1,
        ROOM,
    )
    .unwrap();
    near(cell.voltage(), 3.32, 0.01, "pleine, V");
    cell.connect(Circuit::Load(10.0)).unwrap();
    cell.advance(9000.0).unwrap();
    near(cell.voltage(), 3.32, 0.12, "presque vide, V");
}

/// ISO 9224 : `d = r t^b` ; exemple publié, C5 pendant 10 ans avec 130 µm la première année.
#[test]
fn steel_rusts_slower_and_slower() {
    let steel = Corroding::Steel;
    let depth = |air, years| steel.depth(air, years).unwrap();
    let [low, high] = steel.first_year(Atmosphere::Marine);
    let mean = 0.5 * (low + high);
    near(
        depth(Atmosphere::Marine, 10.0) / mean * 130.0,
        433.0,
        1.0,
        "C5, µm",
    );
    near(
        depth(Atmosphere::Marine, 50.0) / mean * 130.0,
        1112.0,
        1.0,
        "50 ans, µm",
    );
    for pair in Atmosphere::ALL.windows(2) {
        assert!(depth(pair[0], 5.0) < depth(pair[1], 5.0));
        let zinc = Corroding::Zinc.depth(pair[1], 5.0).unwrap();
        assert!(zinc < 0.5 * depth(pair[1], 5.0));
    }
    near(steel.product_ratio(), 1.914, 0.001, "rouille par kg de fer");
    // La rouille est bien le sens spontané, avec l'oxygène de l'air.
    let oxygen = Couple::new(Compound::oxygen(), Compound::water()).unwrap();
    let iron = Couple::new(Compound::ferrous_ion(), Compound::iron()).unwrap();
    assert!(Redox::new(&oxygen, &iron).unwrap().voltage(ROOM) > 1.0);
}

#[test]
fn alkali_metals_explode_only_as_observed() {
    let (sodium, lithium) = (AlkaliMetal::Sodium, AlkaliMetal::Lithium);
    let celsius = |t: f64| t + 273.15;
    // Essais de 2 g : 2 à 6 s le plus souvent, plus de 10 s ou jamais sous 15 °C.
    let delay = |t: f64| sodium.plunged_explosion_delay(celsius(20.0), celsius(t));
    near(delay(40.0).unwrap(), 5.08, 0.05, "délai, s");
    assert_eq!(delay(10.0), None);
    // Le lithium doit être fondu et très chaud, et l'eau tiède.
    let explodes = |metal: f64, water: f64| {
        lithium
            .plunged_explosion_delay(celsius(metal), celsius(water))
            .is_some()
    };
    assert!(explodes(450.0, 50.0));
    assert!(!explodes(20.0, 50.0) && !explodes(450.0, 20.0));
    assert_eq!(sodium.engaged(0.02), 0.02);
    assert_eq!(sodium.engaged(50.0), 0.1);
    near(
        1e-3 * sodium.blast_energy(0.1),
        64.1,
        0.1,
        "souffle de 100 g, kJ",
    );
    // Vapeur saturante à 25 °C : 3 169 Pa.
    let wet = sodium.humid_air_rate(ROOM, 1.0);
    near(
        wet / 4.5e-3 * 8.314_462_6 * ROOM,
        3169.0,
        10.0,
        "vapeur, Pa",
    );
    assert_eq!(sodium.humid_air_rate(ROOM, 0.0), 0.0);
    assert!(wet < 2e-3 * sodium.rate(ROOM, 0.0));
}

/// Un bloc de lithium, de sodium ou de magnésium continue de brûler ; le fer, l'aluminium, le
/// cuivre et le zinc perdent plus de chaleur qu'ils n'en reçoivent, et s'éteignent.
#[test]
fn only_three_metals_burn_as_a_block() {
    let burning: Vec<MetalFire> = (MetalFire::ALL.into_iter())
        .filter(|m| m.sustains())
        .collect();
    for metal in MetalFire::ALL {
        println!(
            "{metal:?} : {:.0} kW/m² reçus, {:.0} perdus, {:.1} kg/(m²·h)",
            1e-3 * metal.kept(),
            1e-3 * metal.lost(),
            3600.0 * metal.rate()
        );
    }
    assert_eq!(
        burning,
        [MetalFire::Lithium, MetalFire::Sodium, MetalFire::Magnesium]
    );
    near(
        3600.0 * MetalFire::Sodium.rate(),
        27.0,
        0.1,
        "sodium, kg/(m²·h)",
    );
}

/// Un excès d'acide fort : la diffusion vers des grains qui rapetissent donne
/// `r² = r₀² − 2 D c V t`, `V` le volume de solide par mole d'acide.
#[test]
fn zinc_grains_shrink_as_the_exact_law() {
    let hydrogen = Couple::new(Compound::proton(), Compound::hydrogen()).unwrap();
    let zinc = Couple::new(Compound::zinc_ion(), Compound::zinc()).unwrap();
    let mut acid = Solution::new(1e-3, ROOM)
        .unwrap()
        .with_change(Redox::new(&hydrogen, &zinc).unwrap().change());
    acid.pour(&[(Compound::proton(), 1.0), (Compound::chloride(), 1.0)])
        .unwrap();
    let (moles, radius, density) = (1e-4, 1e-4, 7140.0);
    let mut grains = Dissolving::new(acid, Compound::zinc(), moles, radius, density).unwrap();
    let volume = Compound::zinc().molar_mass() / density / 2.0;
    let end = radius * radius / (2.0 * 9.31e-9 * 1000.0 * volume);
    grains.advance(0.5 * end).unwrap();
    near(grains.left() / moles, 0.5f64.powf(1.5), 0.01, "à mi-temps");
    grains.advance(0.6 * end).unwrap();
    near(grains.left(), 0.0, 1e-9, "fin");
    near(
        grains.solution().amount(Compound::hydrogen()),
        moles,
        1e-9,
        "dihydrogène",
    );
}

/// La craie en poudre met des minutes à s'user, des heures à finir, et arrive au même équilibre que le mélange immédiat.
#[test]
fn chalk_dissolves_slowly_toward_the_same_end() {
    let mut water = Solution::new(1e-3, ROOM).unwrap();
    water.pour(&[(Compound::acetic_acid(), 0.4)]).unwrap();
    let mut chalk = Dissolving::new(water, Compound::calcite(), 0.1, 5e-5, 2710.0).unwrap();
    chalk.advance(60.0).unwrap();
    println!("après une minute : {:.4} mol", chalk.left());
    assert!((0.05..0.099).contains(&chalk.left()));
    chalk.advance(2e5).unwrap();
    assert_eq!(chalk.left(), 0.0);
    let at_once = litre(&[(Compound::acetic_acid(), 0.4), (Compound::calcite(), 0.1)]);
    near(chalk.solution().ph(), at_once.ph(), 1e-6, "pH final");
    near(chalk.solution().heat(), at_once.heat(), 0.01, "chaleur, J");
}

/// EN 1993-5 : la mer ronge plus que l'eau douce. Zinc : mesures compilées par Porter (1994).
#[test]
fn metals_corrode_under_water() {
    let depth = |bath, years| 1e3 * Corroding::Steel.immersed_depth(bath, years).unwrap();
    near(depth(Bath::Sea, 25.0), 0.90, 1e-12, "mer, 25 ans, mm");
    near(depth(Bath::Sea, 37.5), 1.325, 1e-12, "mer, 37,5 ans, mm");
    near(
        depth(Bath::Fresh, 100.0),
        1.40,
        1e-12,
        "eau douce, 100 ans, mm",
    );
    near(
        depth(Bath::Fresh, 200.0),
        2.40,
        1e-12,
        "eau douce, 200 ans, mm",
    );
    assert_eq!(depth(Bath::Sea, 0.0), 0.0);
    let zinc = |bath, years| 1e6 * Corroding::Zinc.immersed_depth(bath, years).unwrap();
    near(zinc(Bath::Fresh, 4.0), 52.0, 1e-9, "zinc, lac, 4 ans, µm");
    near(zinc(Bath::Fresh, 8.0), 80.0, 1e-9, "zinc, lac, 8 ans, µm");
    near(zinc(Bath::Sea, 4.0), 80.0, 1e-9, "zinc, mer, 4 ans, µm");
    // Points indépendants, Kure Beach : 48 µm/an sur six mois, 13 sur cinq ans.
    near(
        zinc(Bath::Sea, 0.5) / 0.5,
        48.0,
        15.0,
        "zinc, mer, six mois",
    );
    near(zinc(Bath::Sea, 5.0) / 5.0, 13.0, 7.0, "zinc, mer, cinq ans");
}

/// Loi de Wang : usure en `Ah^0,55`, plus rapide à chaud. Une pile usée garde sa tension et
/// perd de la charge.
#[test]
fn a_worn_battery_holds_less() {
    let fade = |cycles| phosphate_fade(cycles, ROOM);
    near(fade(1000.0) / fade(100.0), 10f64.powf(0.55), 1e-9, "loi");
    println!("1 000 cycles : {:.1} %", 100.0 * fade(1000.0));
    assert!((0.03..0.12).contains(&fade(1000.0)));
    assert!(phosphate_fade(1000.0, 318.15) > 2.0 * fade(1000.0));
    let copper = Couple::new(Compound::copper_ion(), Compound::copper()).unwrap();
    let zinc = Couple::new(Compound::zinc_ion(), Compound::zinc()).unwrap();
    let half =
        |couple, ion, metal, moles| Half::new(couple, 1e-3, &[(ion, 0.5), (metal, moles)]).unwrap();
    let new = Cell::new(
        half(copper, Compound::copper_ion(), Compound::copper(), 0.1),
        half(zinc, Compound::zinc_ion(), Compound::zinc(), 0.1),
        1.0,
        ROOM,
    )
    .unwrap();
    let worn = new.worn(0.2).unwrap();
    assert_eq!(worn.voltage(), new.voltage());
    near(worn.limits()[1] / new.limits()[1], 0.8, 1e-12, "charge");
    assert!(new.worn(1.0).is_err());
}
