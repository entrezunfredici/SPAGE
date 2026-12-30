//! Jonctions P-N : comparaison à une résolution indépendante par dichotomie.

use physics_electromagnetism::{Branch, Diode, Junction, Semiconductor, solve_junctions};

fn silicon(area: f64, t: f64, sun: f64) -> Junction {
    let (p, _) = Semiconductor::doped("SILICIUM P").unwrap();
    p.junction(&p, area, t, sun)
}

/// Source `emf`, résistance `r` et jonction en boucle : courant et tension de la jonction.
fn loop_of(junction: Junction, emf: f64, r: f64, reversed: bool) -> (f64, f64) {
    let ends = if reversed { [0, 1] } else { [1, 0] };
    let mut branches = [
        Branch {
            ends: [0, 1],
            resistance: r,
            emf,
        },
        Branch {
            ends,
            resistance: 1.0,
            emf: 0.0,
        },
    ];
    let mut diodes = [Diode {
        branch: 1,
        reversed,
        junction,
        volts: 0.0,
    }];
    let flow = solve_junctions(2, &mut branches, &[0.0; 2], &mut diodes).unwrap();
    (flow.currents[0], diodes[0].volts)
}

/// La tension `v` d'une boucle en série : `V + R I(V) = E`, résolue par dichotomie.
fn bisection(junction: Junction, emf: f64, r: f64) -> f64 {
    let (mut low, mut high) = (-emf.abs() - 1.0, emf.abs() + 1.0);
    for _ in 0..200 {
        let v = 0.5 * (low + high);
        if v + r * junction.current(v).0 > emf {
            high = v;
        } else {
            low = v;
        }
    }
    0.5 * (low + high)
}

#[test]
fn a_diode_lets_current_through_one_way() {
    let junction = silicon(0.01, 300.0, 0.0);
    for (emf, r) in [(12.6, 0.1), (1.0, 10.0), (0.3, 1.0), (500.0, 0.01)] {
        for reversed in [false, true] {
            let (current, volts) = loop_of(junction, emf, r, reversed);
            let expected = bisection(junction, emf, r);
            assert!(
                (volts - expected).abs() < 1e-6,
                "{emf} V : {volts} au lieu de {expected}"
            );
            let i = junction.current(expected).0;
            assert!(
                (current - i).abs() <= 1e-4 * i.abs() + 1e-9,
                "{current} au lieu de {i}"
            );
        }
    }
    let (blocked, _) = loop_of(junction, -12.6, 0.1, false);
    assert!(blocked.abs() < 1e-6, "{blocked} A à rebours");
    // Un silicium passant a environ 0,6 V à ses bornes, une DEL bleue près de 3 V.
    let (_, volts) = loop_of(junction, 12.6, 10.0, false);
    assert!((0.5..0.75).contains(&volts), "{volts}");
    let (p, _) = Semiconductor::doped("INGAN P").unwrap();
    let (_, volts) = loop_of(p.junction(&p, 0.01, 300.0, 0.0), 12.6, 10.0, false);
    assert!((2.6..3.1).contains(&volts), "{volts}");
}

#[test]
fn a_hot_diode_drops_less_voltage() {
    let (_, cold) = loop_of(silicon(0.01, 300.0, 0.0), 12.6, 10.0, false);
    let (_, hot) = loop_of(silicon(0.01, 350.0, 0.0), 12.6, 10.0, false);
    // Environ −2 mV par kelvin.
    let per_kelvin = (hot - cold) / 50.0;
    assert!((-2.5e-3..-1.5e-3).contains(&per_kelvin), "{per_kelvin}");
}

#[test]
fn a_lit_cell_gives_its_current_and_voltage() {
    let junction = silicon(0.09, 300.0, 1.0);
    // En court-circuit, tout le courant de la lumière, 400 A/m², qui sort par le côté P.
    let (short, _) = loop_of(junction, 0.0, 1e-4, false);
    assert!((short + 36.0).abs() < 0.01, "{short}");
    // Ouverte : `V = n V_T ln(1 + I_photo / I_s)`, près de 0,6 V.
    let (_, open) = loop_of(junction, 0.0, 1e9, false);
    let expected = junction.slope * (junction.photo / junction.saturation).ln_1p();
    assert!(
        (open - expected).abs() < 1e-6,
        "{open} au lieu de {expected}"
    );
    assert!((0.55..0.7).contains(&open), "{open}");
}
