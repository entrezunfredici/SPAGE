use super::*;

/// Étoile et planète à leur plus courte distance, centre de masse immobile.
fn pair(star: f64, planet: f64, orbit: Orbit) -> System {
    let ([x, _], [_, vy]) = orbit.at(0.0);
    let (r, v) = (DVec3::X * x, DVec3::Y * vy);
    let total = star + planet;
    let (heavy, light) = (planet / total, star / total);
    System::new(vec![
        Body::new(star, 1.0, -heavy * r, -heavy * v),
        Body::new(planet, 1.0, light * r, light * v),
    ])
    .expect("valeurs valides")
}

/// Écart à l'ellipse exacte après une période, rapporté au demi-grand axe.
fn error_after_one_turn(steps: u32) -> f64 {
    let (star, planet) = (2e30, 4e29);
    let orbit = Orbit {
        mu: G * (star + planet),
        semi_major: 1.5e11,
        eccentricity: 0.4,
    };
    let turn = period(orbit.mu, orbit.semi_major);
    let mut system = pair(star, planet, orbit);
    // Trois dixièmes de tour : à un tour entier, l'erreur de phase s'annule en partie.
    let h = 0.3 * turn / f64::from(steps);
    (0..steps).for_each(|_| system.step(h));
    let [x, y] = orbit.at(0.3 * turn).0;
    let [a, b] = system.bodies() else {
        panic!("deux corps")
    };
    (b.position - a.position).distance(DVec3::new(x, y, 0.0)) / orbit.semi_major
}

#[test]
fn two_bodies_follow_kepler_at_order_two() {
    let coarse = error_after_one_turn(1000);
    let fine = error_after_one_turn(2000);
    assert!(fine < 1e-4, "{fine}");
    assert!((3.8..4.2).contains(&(coarse / fine)), "{coarse} {fine}");
}

#[test]
fn an_orbit_keeps_its_energy_and_momenta_for_a_hundred_turns() {
    let orbit = Orbit {
        mu: G * 2.4e30,
        semi_major: 1.5e11,
        eccentricity: 0.4,
    };
    let mut system = pair(2e30, 4e29, orbit);
    let (energy, spin) = (system.energy(), system.angular_momentum());
    let scale = 4e29 * circular_speed(orbit.mu, orbit.semi_major);
    let h = period(orbit.mu, orbit.semi_major) / 1000.0;
    for _ in 0..100_000 {
        system.step(h);
        assert!((system.energy() / energy - 1.0).abs() < 1e-4);
    }
    assert!(system.momentum().length() < 1e-10 * scale);
    assert!((system.angular_momentum() - spin).length() < 1e-10 * spin.length());
}

#[test]
fn the_earth_takes_a_year_at_one_astronomical_unit() {
    let au = 1.495_978_707e11;
    let days = period(SUN_GM, au) / 86_400.0;
    assert!((days - 365.256).abs() < 0.01, "{days}");
    assert!((escape_speed(SUN_GM, au) / circular_speed(SUN_GM, au) - 2f64.sqrt()).abs() < 1e-15);
}

#[test]
fn a_body_above_escape_speed_never_returns() {
    let (mu, r) = (G * 2e30, 1.5e11);
    let launch = |factor: f64| {
        let v = factor * escape_speed(mu, r);
        let mut system = System::new(vec![
            Body::new(2e30, 1e9, DVec3::ZERO, DVec3::ZERO),
            Body::new(1.0, 1.0, DVec3::X * r, DVec3::Y * v),
        ])
        .expect("valeurs valides");
        for _ in 0..200_000 {
            system.step(5000.0);
        }
        let [star, probe] = system.bodies() else {
            panic!("deux corps")
        };
        probe.position.distance(star.position) / r
    };
    assert!(launch(1.01) > 10.0);
    assert!(launch(0.8) < 2.0);
}

#[test]
fn colliding_bodies_merge_and_keep_mass_and_momentum() {
    let mut system = System::new(vec![
        Body::new(3e24, 6e6, DVec3::ZERO, DVec3::X * 100.0),
        Body::new(1e24, 4e6, DVec3::X * 3e7, -DVec3::X * 5000.0),
    ])
    .expect("valeurs valides");
    let momentum = system.momentum();
    for _ in 0..10_000 {
        system.step(1.0);
    }
    let [one] = system.bodies() else {
        panic!("les corps se sont rencontrés")
    };
    assert!((one.mass() / 4e24 - 1.0).abs() < 1e-12);
    assert!((system.momentum() - momentum).length() < 1e-9 * momentum.length());
}

#[test]
fn a_body_without_mass_is_refused() {
    let body = Body::new(0.0, 1.0, DVec3::ZERO, DVec3::ZERO);
    assert_eq!(System::new(vec![body]), Err(InvalidBody));
}

/// Corps répartis sur une spirale, assez écartés pour ne pas se toucher.
fn cloud(count: u32) -> System {
    let bodies = (0..count).map(|k| {
        let (angle, r) = (2.4 * f64::from(k), 1e10 * f64::from(k + 1).sqrt());
        let place = DVec3::new(angle.cos(), angle.sin(), 0.1 * (angle * 0.7).sin()) * r;
        let turn = DVec3::new(-angle.sin(), angle.cos(), 0.0) * 3000.0;
        Body::new(1e26, 1e6, place, turn)
    });
    System::new(bodies.collect()).expect("valeurs valides")
}

#[test]
fn a_hundred_bodies_keep_their_momenta() {
    let mut system = cloud(100);
    let (momentum, spin) = (system.momentum(), system.angular_momentum());
    let scale = 100.0 * 1e26 * 3000.0;
    (0..1000).for_each(|_| system.step(1000.0));
    assert_eq!(system.bodies().len(), 100);
    assert!((system.momentum() - momentum).length() < 1e-10 * scale);
    assert!((system.angular_momentum() - spin).length() < 1e-10 * spin.length());
}

/// Coût d'un pas selon le nombre de corps (jalon G1). En release :
/// `cargo test --release -p physics-gravitation cost -- --ignored --nocapture`.
#[test]
#[ignore = "mesure"]
fn cost_of_a_step_by_number_of_bodies() {
    for count in [2, 10, 100, 1000, 3000, 10_000] {
        let mut system = cloud(count);
        let steps = (20_000_000 / (u64::from(count) * u64::from(count))).clamp(3, 100_000);
        let start = std::time::Instant::now();
        (0..steps).for_each(|_| system.step(1.0));
        let each = start.elapsed().as_secs_f64() / steps as f64;
        println!("{count} corps : {:.4} ms par pas", 1e3 * each);
    }
}
