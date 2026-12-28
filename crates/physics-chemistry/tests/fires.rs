//! Poudres et métaux arrosés, batteries qui s'emballent.
//! Tolérances : `.agents/validation/reference-cases.md`.

use physics_chemistry::{Cathode, Compound, HotCell, MetalFire};

/// Durées mesurées : 120 µm de magnésium en 16,8 ms (cité par Chozev et Kol, 1985). La loi, tirée
/// de l'aluminium, ne vaut pour les autres métaux qu'à un facteur 2.
#[test]
fn grains_burn_and_blocks_do_not() {
    let time = MetalFire::Magnesium.grain_time(120e-6);
    println!("magnésium, 120 µm : {:.1} ms", 1e3 * time);
    assert!(time / 16.8e-3 < 2.0 && time / 16.8e-3 > 0.5);
    for metal in MetalFire::ALL {
        let largest = (0..400)
            .map(|k| 1e-6 * 1.03f64.powi(k))
            .filter(|d| metal.grain_burns(*d))
            .fold(0.0, f64::max);
        println!(
            "{metal:?} : jusqu'à {:.2} mm, 50 µm en {:.1} ms",
            1e3 * largest,
            1e3 * metal.grain_time(50e-6)
        );
        // NIOSH : fer, zinc, aluminium et magnésium s'enflamment en nuage, pas le cuivre.
        assert_eq!(metal.grain_burns(20e-6), metal != MetalFire::Copper);
        if !metal.sustains() {
            assert!(!metal.grain_burns(0.05), "{metal:?} en bloc");
        }
    }
}

/// Peu d'eau attise, beaucoup éteint ; l'hydrogène fait le compte de l'oxygène.
#[test]
fn a_little_water_feeds_a_magnesium_fire_and_a_lot_stops_it() {
    let metal = MetalFire::Magnesium;
    let change = metal.in_steam();
    println!("{} : {:.1} kJ", change.equation(), 1e-3 * change.heat());
    assert!((change.heat() - 359.88e3).abs() < 10.0);
    let net = |water: f64| {
        let sprayed = metal.sprayed(water);
        metal.kept() - metal.lost() + sprayed.kept - sprayed.cooled
    };
    assert_eq!(metal.sprayed(0.0).burned, 0.0);
    assert!(net(0.01) > 2.0 * net(0.0) && net(0.2) < 0.0);
    let small = metal.sprayed(0.01);
    let water = 0.01 / Compound::steam().molar_mass();
    assert!((small.hydrogen - water).abs() < 1e-12);
    let limit = (0..1000)
        .map(|k| 1e-3 * f64::from(k))
        .find(|w| net(*w) < 0.0);
    println!("éteint à partir de {limit:?} kg/(m²·s)");
}

/// Bugryniec et al. (2020), phosphate de fer : moins de 50 K au-dessus du four jusqu'à 185 °C,
/// environ 150 K à 218 °C ; le modèle en donne ici un tiers de moins, faute des réactions
/// lentes qu'ils ajoutent. Cobalt : la limite mesurée est entre 145 et 155 °C (Hatchard et al.).
#[test]
fn a_battery_runs_away_only_in_a_hot_enough_oven() {
    let bake = |cathode: Cathode, celsius: f64| {
        let mut cell = HotCell::new(cathode, 289.65).unwrap();
        for _ in 0..90 {
            cell.advance(273.15 + celsius, 0.0, 60.0).unwrap();
        }
        println!(
            "{cathode:?}, four à {celsius} °C : au plus {:.0} °C, {:.1} kJ, soupape {}",
            cell.hottest() - 273.15,
            1e-3 * cell.released(),
            cell.vented()
        );
        cell.hottest() - 273.15 - celsius
    };
    let phosphate = |t: f64| bake(Cathode::IronPhosphate, t);
    let cobalt = |t: f64| bake(Cathode::CobaltOxide, t);
    assert!(phosphate(140.0) < 10.0 && phosphate(185.0) < 50.0);
    assert!((75.0..180.0).contains(&phosphate(218.0)));
    assert!(cobalt(145.0) < 15.0 && cobalt(155.0) > 100.0);
    // À l'air de la pièce, rien ne se passe.
    assert!(cobalt(25.0) < 0.1);
}
