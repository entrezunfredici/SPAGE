//! Cas « Articulations » de `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, DVec3, ForceModel, Particle, Simulation, Sphere};
use physics_dynamics::UniformGravity;

const G: f64 = engine_core::EARTH_GRAVITY;
/// Masse, rayon de la boule et distance de son centre au pivot.
const MASS: f64 = 2.0;
const RADIUS: f64 = 0.1;
const ARM: f64 = 1.0;

fn gravity() -> Box<dyn ForceModel> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    Box::new(UniformGravity::new(field).unwrap())
}

fn ball() -> Collider {
    Collider::new(Arc::new(Sphere::new(RADIUS).unwrap()), 0.0).unwrap()
}

fn particle(position: DVec3, velocity: DVec3) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(MASS)).unwrap()
}

/// Pivot du pendule, au-dessus de l'origine.
fn pivot() -> DVec3 {
    DVec3::new(0.0, 0.0, 2.0)
}

/// Boule au bout d'un bras de `ARM`, écartée de `angle` de la verticale, lâchée
/// sans vitesse et attachée au pivot.
fn pendulum(angle: f64, step: f64) -> (Simulation, BodyId) {
    let start = pivot() + ARM * DVec3::new(angle.sin(), 0.0, -angle.cos());
    let mut simulation =
        Simulation::new(particle(start, DVec3::ZERO), Vec::new(), Time(step)).unwrap();
    simulation.add_field(gravity()).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball()).unwrap();
    simulation.pin_to_world(id, pivot()).unwrap();
    (simulation, id)
}

/// Angle du bras avec la verticale descendante.
fn angle(simulation: &Simulation, id: BodyId) -> f64 {
    let arm = simulation.body(id).unwrap().position().0 - pivot();
    arm.x.atan2(-arm.z)
}

/// Pendule pesant : `I θ'' = -m g L sin θ`, `I = I_boule + m L²`.
fn stiffness() -> f64 {
    let inertia = 0.4 * MASS * RADIUS * RADIUS + MASS * ARM * ARM;
    MASS * G * ARM / inertia
}

/// Période exacte : `T = 4 K(sin(θ₀/2)) / k`, `K` par la moyenne
/// arithmético-géométrique (indépendant du moteur).
fn exact_period(amplitude: f64) -> f64 {
    let modulus = (amplitude / 2.0).sin();
    let (mut a, mut b) = (1.0_f64, (1.0 - modulus * modulus).sqrt());
    // La moyenne converge de façon quadratique : quelques tours suffisent.
    for _ in 0..30 {
        (a, b) = (0.5 * (a + b), (a * b).sqrt());
    }
    let elliptic = std::f64::consts::PI / (2.0 * a);
    4.0 * elliptic / stiffness().sqrt()
}

/// Angle de l'équation du pendule, intégrée par Runge-Kutta d'ordre 4 à très
/// petit pas.
fn reference_angle(amplitude: f64, time: f64) -> f64 {
    let k2 = stiffness();
    let steps = (time / 1e-4).round() as usize;
    let h = time / steps as f64;
    let rate = |theta: f64| -k2 * theta.sin();
    let (mut theta, mut omega) = (amplitude, 0.0);
    for _ in 0..steps {
        let (k1, l1) = (omega, rate(theta));
        let (k2_, l2) = (omega + 0.5 * h * l1, rate(theta + 0.5 * h * k1));
        let (k3, l3) = (omega + 0.5 * h * l2, rate(theta + 0.5 * h * k2_));
        let (k4, l4) = (omega + h * l3, rate(theta + h * k3));
        theta += h / 6.0 * (k1 + 2.0 * k2_ + 2.0 * k3 + k4);
        omega += h / 6.0 * (l1 + 2.0 * l2 + 2.0 * l3 + l4);
    }
    theta
}

#[test]
fn the_period_follows_the_exact_pendulum_for_any_amplitude() {
    // Période mesurée entre deux passages montants par zéro, interpolés.
    let h = 1e-3;
    for amplitude in [0.1, 1.0, 2.0] {
        let (mut simulation, id) = pendulum(amplitude, h);
        let mut previous = angle(&simulation, id);
        let mut crossings: Vec<f64> = Vec::new();
        while crossings.len() < 3 {
            assert!(
                simulation.step() < 20_000,
                "pas de passage par zéro : {crossings:?}"
            );
            simulation.advance().unwrap();
            let now = angle(&simulation, id);
            if previous < 0.0 && now >= 0.0 {
                let fraction = -previous / (now - previous);
                crossings.push((simulation.step() as f64 - 1.0 + fraction) * h);
            }
            previous = now;
        }
        let period = (crossings[2] - crossings[0]) / 2.0;
        let exact = exact_period(amplitude);
        assert!(
            (period - exact).abs() <= 1e-5 * exact,
            "amplitude {amplitude} : {period} s contre {exact} s"
        );
    }
}

#[test]
fn the_angle_converges_at_second_order_to_the_pendulum_equation() {
    let (amplitude, time) = (1.0, 3.0);
    let exact = reference_angle(amplitude, time);
    let mut errors = Vec::new();
    for steps in [300_u32, 600, 1200] {
        let (mut simulation, id) = pendulum(amplitude, time / f64::from(steps));
        for _ in 0..steps {
            simulation.advance().unwrap();
        }
        errors.push((angle(&simulation, id) - exact).abs());
    }
    // Mesuré : 4.7e-4, 1.2e-4, 3.0e-5 rad pour 300, 600 et 1200 pas.
    assert!(errors[2] <= 5e-5, "{errors:?}");
    for pair in errors.windows(2) {
        let ratio = pair[0] / pair[1];
        assert!((3.8..=4.2).contains(&ratio), "{errors:?}");
    }
}

#[test]
fn the_pivot_holds_and_the_energy_is_kept() {
    let (mut simulation, id) = pendulum(1.5, 1e-3);
    let start = simulation.mechanical_energy().0;
    let (mut gap, mut drift) = (0.0_f64, 0.0_f64);
    for _ in 0..10_000 {
        simulation.advance().unwrap();
        let body = simulation.body(id).unwrap();
        // L'écart au pivot : la boule est à `ARM` du pivot, et son bras tourne avec elle.
        gap = gap.max(((body.position().0 - pivot()).length() - ARM).abs());
        drift = drift.max(((simulation.mechanical_energy().0 - start) / start.abs()).abs());
    }
    assert!(gap <= 1e-9, "écart {gap} m");
    assert!(drift <= 1e-5, "énergie {drift}");
}

#[test]
fn a_double_pendulum_keeps_its_joints_and_its_energy() {
    let mut simulation = Simulation::new(
        particle(pivot() + DVec3::new(ARM, 0.0, 0.0), DVec3::ZERO),
        Vec::new(),
        Time(5e-4),
    )
    .unwrap();
    let upper = simulation.bodies().next().unwrap();
    let lower = simulation
        .add_body(
            particle(pivot() + DVec3::new(ARM, 0.0, -ARM), DVec3::ZERO),
            Vec::new(),
        )
        .unwrap();
    simulation.add_field(gravity()).unwrap();
    for id in [upper, lower] {
        simulation.set_collider(id, ball()).unwrap();
    }
    simulation.pin_to_world(upper, pivot()).unwrap();
    simulation
        .pin_bodies(upper, lower, pivot() + DVec3::new(ARM, 0.0, 0.0))
        .unwrap();
    assert_eq!(simulation.pin_count(), 2);
    let start = simulation.mechanical_energy().0;
    let (mut gap, mut drift) = (0.0_f64, 0.0_f64);
    for _ in 0..10_000 {
        simulation.advance().unwrap();
        let a = simulation.body(upper).unwrap().position().0;
        let b = simulation.body(lower).unwrap().position().0;
        gap = gap.max(((a - pivot()).length() - ARM).abs());
        gap = gap.max(((b - a).length() - ARM).abs());
        drift = drift.max(((simulation.mechanical_energy().0 - start) / start.abs()).abs());
    }
    // Le second corps pend à son tour du premier : la distance des centres reste
    // celle de départ (`ARM`), le mouvement est chaotique mais borné.
    assert!(gap <= 1e-9, "écart {gap} m");
    assert!(drift <= 2e-3, "énergie {drift}");
}

#[test]
fn a_joint_between_free_bodies_keeps_momentum_and_angular_momentum() {
    let mut simulation = Simulation::new(
        particle(DVec3::new(-0.5, 0.0, 0.0), DVec3::new(0.0, 1.0, 0.3)),
        Vec::new(),
        Time(1e-3),
    )
    .unwrap();
    let a = simulation.bodies().next().unwrap();
    let b = simulation
        .add_body(
            particle(DVec3::new(0.5, 0.0, 0.0), DVec3::new(0.2, -0.4, 0.0)),
            Vec::new(),
        )
        .unwrap();
    for id in [a, b] {
        simulation.set_collider(id, ball()).unwrap();
    }
    simulation.pin_bodies(a, b, DVec3::ZERO).unwrap();
    let total = |simulation: &Simulation| {
        let mut linear = DVec3::ZERO;
        let mut angular = DVec3::ZERO;
        for id in [a, b] {
            let body = simulation.body(id).unwrap();
            let momentum = body.velocity().0 * MASS;
            linear += momentum;
            angular += body.position().0.cross(momentum);
            let rotation = simulation.rotation(id).unwrap();
            angular += 0.4 * MASS * RADIUS * RADIUS * rotation.angular_velocity;
        }
        (linear, angular)
    };
    let (p0, l0) = total(&simulation);
    for _ in 0..3_000 {
        simulation.advance().unwrap();
    }
    let (p, l) = total(&simulation);
    assert!((p - p0).length() <= 1e-9, "{p0} -> {p}");
    // Les deux corps tournent l'un autour de l'autre, rien ne les ralentit.
    assert!((l - l0).length() <= 1e-4, "{l0} -> {l}");
}

#[test]
fn a_pin_is_refused_without_a_shape_or_for_an_unknown_body() {
    let mut simulation =
        Simulation::new(particle(DVec3::ZERO, DVec3::ZERO), Vec::new(), Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    assert!(simulation.pin_to_world(id, DVec3::Z).is_err());
    simulation.set_collider(id, ball()).unwrap();
    assert!(
        simulation
            .pin_to_world(id, DVec3::new(f64::NAN, 0.0, 0.0))
            .is_err()
    );
    assert!(simulation.pin_bodies(id, id, DVec3::Z).is_err());
    assert!(simulation.pin_to_world(id, DVec3::Z).is_ok());
    // Retirer le corps retire sa rotule.
    assert!(simulation.remove_body(id));
    assert_eq!(simulation.pin_count(), 0);
}

/// Pendule qui rencontre un obstacle fixe : la rotule et le contact doivent être
/// tenus **ensemble**.
fn pendulum_with_obstacle(restitution: f64) -> (Simulation, BodyId, DVec3) {
    let (mut simulation, id) = pendulum(-0.7, 1e-3);
    let touch = 0.35_f64;
    let bob = pivot() + ARM * DVec3::new(touch.sin(), 0.0, -touch.cos());
    // Sphère fixe de `0.5 m` de rayon, tangente à la boule quand elle est à `touch`.
    let centre = bob + DVec3::new(0.6, 0.0, 0.0);
    let solid = Collider::new(Arc::new(Sphere::new(0.5).unwrap()), restitution).unwrap();
    simulation.add_static(Position(centre), solid).unwrap();
    simulation
        .set_collider(
            id,
            Collider::new(Arc::new(Sphere::new(RADIUS).unwrap()), restitution).unwrap(),
        )
        .unwrap();
    (simulation, id, centre)
}

#[test]
fn a_pendulum_stopped_by_an_obstacle_keeps_its_pivot_and_gains_no_energy() {
    for restitution in [0.0, 0.5] {
        let (mut simulation, id, centre) = pendulum_with_obstacle(restitution);
        let start = simulation.mechanical_energy().0;
        let (mut gap, mut dent, mut gain) = (0.0_f64, 0.0_f64, 0.0_f64);
        for _ in 0..3_000 {
            simulation.advance().unwrap();
            let p = simulation.body(id).unwrap().position().0;
            gap = gap.max(((p - pivot()).length() - ARM).abs());
            dent = dent.max(0.6 - (p - centre).length());
            gain = gain.max((simulation.mechanical_energy().0 - start) / start.abs());
        }
        println!("e={restitution} gap={gap:.2e} dent={dent:.2e} gain={gain:.2e}");
        assert!(gap <= 1e-6, "e={restitution} écart {gap} m");
        assert!(dent <= 1e-3, "e={restitution} pénétration {dent} m");
        assert!(gain <= 1e-6, "e={restitution} énergie gagnée {gain}");
    }
}

/// Une charnière d'axe `y` donne le pendule plan : même période que la
/// référence, et la vitesse le long de l'axe ou hors du plan est supprimée.
#[test]
fn a_hinge_gives_the_planar_pendulum_and_removes_motion_along_its_axis() {
    let h = 1e-3;
    let amplitude: f64 = 1.0;
    let start = pivot() + ARM * DVec3::new(amplitude.sin(), 0.0, -amplitude.cos());
    // Vitesse initiale le long de l'axe de la charnière : elle doit disparaître.
    let mut simulation = Simulation::new(
        particle(start, DVec3::new(0.0, 0.7, 0.0)),
        Vec::new(),
        Time(h),
    )
    .unwrap();
    simulation.add_field(gravity()).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball()).unwrap();
    simulation
        .hinge_to_world(id, pivot(), DVec3::new(0.0, 2.0, 0.0))
        .unwrap();
    assert_eq!(simulation.pin_count(), 2);
    let exact = reference_angle(amplitude, 3.0);
    let mut sideways = 0.0_f64;
    for _ in 0..3_000 {
        simulation.advance().unwrap();
        sideways = sideways.max(simulation.body(id).unwrap().position().0.y.abs());
    }
    assert!(sideways <= 1e-9, "dérive le long de l'axe : {sideways} m");
    let error = (angle(&simulation, id) - exact).abs();
    assert!(error <= 3e-3, "angle : erreur {error} rad");
    // Refus : axe nul, ou corps sans forme.
    let zero = simulation.hinge_to_world(id, pivot(), DVec3::ZERO);
    assert!(zero.is_err());
    assert_eq!(simulation.pin_count(), 2);
}

/// Charnière d'axe `y` ; l'angle de charnière est l'opposé de l'angle `angle()`.
fn hinged(start_angle: f64, gravity_on: bool) -> (Simulation, BodyId) {
    let start = pivot() + ARM * DVec3::new(start_angle.sin(), 0.0, -start_angle.cos());
    let mut simulation =
        Simulation::new(particle(start, DVec3::ZERO), Vec::new(), Time(1e-3)).unwrap();
    if gravity_on {
        simulation.add_field(gravity()).unwrap();
    }
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball()).unwrap();
    simulation
        .hinge_to_world(id, pivot(), DVec3::new(0.0, 1.0, 0.0))
        .unwrap();
    (simulation, id)
}

#[test]
fn a_hinge_limit_stops_the_pendulum_without_opening_the_pivot() {
    let (mut simulation, id) = hinged(-1.0, true);
    // L'angle de charnière se compte depuis la pose (`φ = -1`) : `θ = -φ - 1`.
    // Borne basse `-1.5` : le pendule ne dépasse pas `φ = 0.5`.
    simulation.set_hinge_limits(id, -1.5, 2.0).unwrap();
    let start = simulation.mechanical_energy().0;
    let (mut highest, mut gap, mut gain) = (f64::MIN, 0.0_f64, 0.0_f64);
    for _ in 0..4_000 {
        simulation.advance().unwrap();
        highest = highest.max(angle(&simulation, id));
        let p = simulation.body(id).unwrap().position().0;
        gap = gap.max(((p - pivot()).length() - ARM).abs());
        gain = gain.max((simulation.mechanical_energy().0 - start) / start.abs());
    }
    assert!(highest <= 0.5 + 1e-6, "angle maximal {highest}");
    assert!(
        highest >= 0.5 - 1e-2,
        "la butée n'est pas atteinte : {highest}"
    );
    assert!(gap <= 1e-9, "écart {gap} m");
    assert!(gain <= 1e-6, "énergie gagnée {gain}");
    // Valeurs refusées.
    assert!(simulation.set_hinge_limits(id, 1.0, -1.0).is_err());
    assert!(simulation.set_hinge_limits(id, -4.0, 1.0).is_err());
}

#[test]
fn a_hinge_motor_accelerates_at_the_torque_over_the_inertia_then_holds_its_speed() {
    let (mut simulation, id) = hinged(0.0, false);
    let inertia = 0.4 * MASS * RADIUS * RADIUS + MASS * ARM * ARM;
    let (torque, target) = (4.0, 3.0);
    simulation.set_hinge_motor(id, target, torque).unwrap();
    // Sans gravité : `ω = (τ / I) t` jusqu'à la vitesse visée, atteinte à `t = ω I / τ`.
    let reach = target * inertia / torque;
    let speed = |simulation: &Simulation| {
        let p = simulation.body(id).unwrap().position().0 - pivot();
        simulation.body(id).unwrap().velocity().0.cross(p).y / p.length_squared()
    };
    for _ in 0..1_000 {
        simulation.advance().unwrap();
    }
    // Rotation autour de `+y` : `θ_h` croît, le bras passe de `-z` vers `-x`.
    let expected = torque / inertia * 1.0;
    let measured = -speed(&simulation);
    assert!(
        (measured - expected).abs() <= 1e-3 * expected,
        "{measured} contre {expected} rad/s (butée à {reach} s)"
    );
    for _ in 0..4_000 {
        simulation.advance().unwrap();
    }
    let measured = -speed(&simulation);
    assert!(
        (measured - target).abs() <= 1e-6,
        "vitesse tenue : {measured}"
    );
    assert!(simulation.set_hinge_motor(id, f64::NAN, 1.0).is_err());
}

/// Le travail d'un moteur n'est pas créé par un contact : le bilan d'énergie des
/// rebonds ne doit pas le retirer. Boule tournant autour d'un axe vertical passant
/// par son centre ; une boule élastique (`e = 1`) rebondit dessus **sans
/// frottement** : aucun couple n'est transmis, la vitesse suit `ω = (τ / I) t`
/// comme sans elle.
#[test]
fn a_bounce_does_not_dissipate_the_work_of_a_hinge_motor() {
    let center = DVec3::new(0.0, 0.0, 1.0);
    let mut simulation =
        Simulation::new(particle(center, DVec3::ZERO), Vec::new(), Time(1e-3)).unwrap();
    simulation.add_field(gravity()).unwrap();
    let id = simulation.bodies().next().unwrap();
    let elastic = || Collider::new(Arc::new(Sphere::new(RADIUS).unwrap()), 1.0).unwrap();
    simulation.set_collider(id, elastic()).unwrap();
    simulation.hinge_to_world(id, center, DVec3::Z).unwrap();
    let start = center + DVec3::Z * (2.0 * RADIUS + 0.01);
    let top = simulation
        .add_body(particle(start, DVec3::ZERO), Vec::new())
        .unwrap();
    simulation.set_collider(top, elastic()).unwrap();
    let inertia = 0.4 * MASS * RADIUS * RADIUS;
    // Vitesse visée hors d'atteinte pendant l'essai : le moteur donne tout son couple.
    let (torque, target) = (1e3, 1e9);
    simulation.set_hinge_motor(id, target, torque).unwrap();
    for _ in 0..1_000 {
        simulation.advance().unwrap();
    }
    let spin = simulation.rotation(id).unwrap().angular_velocity.z;
    let expected = torque / inertia * 1.0;
    assert!(
        (spin - expected).abs() <= 1e-6 * expected,
        "{spin} contre {expected} rad/s"
    );
}
