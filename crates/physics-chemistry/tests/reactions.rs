//! Bilans, comparaisons à Cantera 3.2.0 (mêmes données d'espèces) et à des solutions exactes.
//! Tolérances : `.agents/validation/reference-cases.md`.

use physics_chemistry::{
    Arrhenius, ChemistryError, Element, GAS_CONSTANT, Held, Mixture, Reaction, Reactor, Species,
};

const ROOM: f64 = 298.15;
const ATMOSPHERE: f64 = 101_325.0;
const ELEMENTS: [Element; 4] = [
    Element::Carbon,
    Element::Hydrogen,
    Element::Oxygen,
    Element::Nitrogen,
];

fn close(got: f64, wanted: f64, share: f64, what: &str) {
    println!("{what} : {got} pour {wanted}");
    assert!(
        (got / wanted - 1.0).abs() <= share,
        "{what} : {got} au lieu de {wanted}"
    );
}

#[test]
fn a_reaction_must_keep_its_atoms() {
    let (methane, oxygen) = (Species::methane(), Species::oxygen());
    let (gas, steam) = (Species::carbon_dioxide(), Species::water());
    assert_eq!(
        Reaction::new(
            &[(methane, 1.0), (oxygen, 1.0)],
            &[(gas, 1.0), (steam, 2.0)]
        ),
        Err(ChemistryError::Unbalanced)
    );
    let written = Reaction::new(
        &[(methane, 1.0), (oxygen, 2.0)],
        &[(gas, 1.0), (steam, 2.0)],
    )
    .unwrap();
    assert_eq!(written, Reaction::combustion(methane).unwrap());
    assert!(Reaction::combustion(Species::nitrogen()).is_err());
    let burning = Reaction::combustion(Species::dodecane()).unwrap();
    let mass: f64 = (burning.terms().iter())
        .map(|(s, n)| n * s.molar_mass())
        .sum();
    assert!(mass.abs() < 1e-15);
}

/// Enthalpies de formation JANAF à 298,15 K, en kJ/mol : CO₂ −393,51, H₂O −241,83,
/// CH₄ −74,87 ; chaleurs de réaction par la loi de Hess.
#[test]
fn burning_gives_the_heat_of_formation_tables() {
    let methane = Reaction::combustion(Species::methane()).unwrap();
    close(methane.heat(ROOM), 802.3e3, 1e-3, "méthane, J/mol");
    let hydrogen = Reaction::combustion(Species::hydrogen()).unwrap();
    close(hydrogen.heat(ROOM), 241.83e3, 1e-3, "hydrogène, J/mol");
    // Il faut environ 13,1 MJ par kilogramme d'oxygène, quel que soit l'hydrocarbure.
    for fuel in [
        Species::propane(),
        Species::isooctane(),
        Species::dodecane(),
    ] {
        let burning = Reaction::combustion(fuel).unwrap();
        let per_oxygen = burning.heating_value() / burning.needs(Species::oxygen());
        close(per_oxygen, 13.1e6, 0.05, fuel.name());
    }
}

/// Température (K) de flamme à l'air libre, température et pression (Pa) dans une enceinte.
#[test]
fn flames_agree_with_cantera() {
    let cases = [
        (Species::methane(), 1.0, 2224.62, 2585.91, 891_462.0),
        (Species::methane(), 0.6, 1664.56, 2018.40, 686_238.0),
        (Species::methane(), 1.4, 1978.52, 2403.26, 877_570.0),
        (Species::propane(), 1.0, 2265.71, 2629.58, 945_421.0),
        (Species::isooctane(), 1.0, 2270.64, 2635.29, 963_878.0),
        (Species::dodecane(), 0.6, 1708.19, 2072.65, 730_986.0),
        (Species::dodecane(), 1.0, 2276.31, 2641.38, 970_005.0),
        (Species::dodecane(), 1.4, 2062.95, 2510.68, 998_930.0),
        (Species::hydrogen(), 1.0, 2379.87, 2748.31, 810_979.0),
    ];
    for (fuel, richness, free, closed, pressure) in cases {
        let fresh = Mixture::with_air(fuel, richness).unwrap();
        let (t, p, burned) = fresh.burn(ROOM, ATMOSPHERE, Held::Pressure).unwrap();
        close(t, free, 1e-5, fuel.name());
        assert_eq!(p, ATMOSPHERE);
        for element in ELEMENTS {
            let gap = burned.atoms(element) - fresh.atoms(element);
            assert!(gap.abs() < 1e-10 * fresh.moles(), "{element:?} : {gap}");
        }
        let (t, p, _) = fresh.burn(ROOM, ATMOSPHERE, Held::Volume).unwrap();
        close(t, closed, 1e-5, "enceinte, K");
        close(p, pressure, 1e-5, "enceinte, Pa");
    }
    let (_, _, burned) = (Mixture::with_air(Species::methane(), 1.0).unwrap())
        .burn(ROOM, ATMOSPHERE, Held::Pressure)
        .unwrap();
    close(
        burned.share(Species::carbon_monoxide()),
        0.00895,
        1e-3,
        "part de CO",
    );
}

/// À l'équilibre, les pressions partielles suivent la constante de chaque réaction.
#[test]
fn equilibrium_obeys_the_law_of_mass_action() {
    let (t, p) = (2400.0, 3.0 * ATMOSPHERE);
    let mixture = (Mixture::with_air(Species::propane(), 1.1).unwrap())
        .equilibrium(t, p)
        .unwrap();
    let burning = Reaction::combustion(Species::carbon_monoxide()).unwrap();
    let quotient: f64 = (burning.terms().iter())
        .map(|(s, n)| (mixture.share(*s) * p / ATMOSPHERE).powf(*n))
        .product();
    close(quotient, burning.equilibrium_constant(t), 1e-9, "CO + ½ O₂");
    // Trop de carbone pour l'oxygène : il faudrait de la suie, que le modèle n'a pas.
    let sooty = Mixture::with_air(Species::propane(), 5.0).unwrap();
    assert!(sooty.equilibrium(t, p).is_err());
}

/// CO + ½ O₂ → CO₂ d'ordre 1 à température tenue : `c = c₀ exp(−k t)`.
#[test]
fn a_first_order_reaction_decays_exponentially() {
    let reaction = Reaction::combustion(Species::carbon_monoxide()).unwrap();
    let law = Arrhenius {
        factor: 1e6,
        exponent: 0.0,
        energy: 1.2e5,
    };
    let t = 1100.0;
    let mixture = Mixture::with_air(Species::carbon_monoxide(), 0.2).unwrap();
    let mut reactor = (Reactor::new(&mixture, t, ATMOSPHERE).unwrap())
        .isothermal()
        .with_reaction(&reaction, law, &[(Species::carbon_monoxide(), 1.0)])
        .unwrap();
    let start = reactor.concentration(Species::carbon_monoxide());
    let duration = 2.0 / law.at(t);
    reactor.advance(duration).unwrap();
    let left = reactor.concentration(Species::carbon_monoxide()) / start;
    close(left, (-2.0f64).exp(), 1e-3, "reste de CO");
    let made = reactor.concentration(Species::carbon_dioxide()) / start;
    assert!((left + made - 1.0).abs() < 1e-12);
}

/// Emballement : le délai suit l'intégrale exacte `∫ dT / (dT/dt)`, puis la température
/// atteint celle que donne le bilan d'énergie.
#[test]
fn a_hot_mixture_ignites_after_its_exact_delay() {
    let fuel = Species::propane();
    let reaction = Reaction::combustion(fuel).unwrap();
    // Loi d'essai, pas une cinétique publiée.
    let law = Arrhenius {
        factor: 1e8,
        exponent: 0.0,
        energy: 1.6e5,
    };
    let fresh = Mixture::with_air(fuel, 0.5).unwrap();
    let t0 = 1000.0;
    let build = || {
        (Reactor::new(&fresh, t0, ATMOSPHERE).unwrap())
            .with_reaction(&reaction, law, &[(fuel, 1.0)])
            .unwrap()
    };
    // Avancement x (mol pour `fresh`) : T(x) par l'énergie interne, puis dt = dx / (k n).
    let burned = |x: f64| {
        let mut parts = fresh.parts().to_vec();
        for (species, n) in reaction.terms() {
            match parts.iter_mut().find(|(s, _)| s == species) {
                Some(part) => part.1 += n * x,
                None => parts.push((*species, n * x)),
            }
        }
        Mixture::new(&parts).unwrap()
    };
    let energy = fresh.internal_energy(t0);
    let temperature = |x: f64| {
        let mixture = burned(x);
        let (mut cold, mut hot) = (t0 - 1.0, 4000.0);
        for _ in 0..60 {
            let middle = 0.5 * (cold + hot);
            if mixture.internal_energy(middle) > energy {
                hot = middle;
            } else {
                cold = middle;
            }
        }
        0.5 * (cold + hot)
    };
    let half = 0.25;
    let slices = 2000;
    let exact: f64 = (0..slices)
        .map(|i| {
            let x = (f64::from(i) + 0.5) * half / f64::from(slices);
            half / f64::from(slices) / (law.at(temperature(x)) * (0.5 - x))
        })
        .sum();
    let mut reactor = build();
    let start = reactor.concentration(fuel);
    let mut previous = (0.0, start);
    let step = exact / 400.0;
    while reactor.concentration(fuel) > 0.5 * start {
        previous = (reactor.time(), reactor.concentration(fuel));
        reactor.advance(step).unwrap();
        assert!(reactor.time() < 2.0 * exact);
    }
    let now = (reactor.time(), reactor.concentration(fuel));
    let share = (previous.1 - 0.5 * start) / (previous.1 - now.1);
    let delay = previous.0 + share * (now.0 - previous.0);
    close(delay, exact, 5e-3, "délai, s");
    reactor.advance(20.0 * exact).unwrap();
    close(reactor.temperature(), temperature(0.5), 1e-6, "fin, K");
    let gas = reactor.pressure() / (GAS_CONSTANT * reactor.temperature());
    let moles = burned(0.5).moles() / fresh.moles();
    close(
        gas,
        moles * ATMOSPHERE / (GAS_CONSTANT * t0),
        1e-9,
        "moles par m³",
    );
}
