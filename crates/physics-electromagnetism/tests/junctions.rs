//! Jonctions P-N : comparaison à une résolution indépendante par dichotomie.

use physics_electromagnetism::{
    Branch, Channel, Diode, GAIN, Junction, Semiconductor, Transistor, gain, solve_junctions,
};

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
    let flow = solve_junctions(2, &mut branches, &[0.0; 2], &mut diodes, &mut [], &mut []).unwrap();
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

/// Émetteur commun : `supply` alimente le collecteur par `rc`, `drive` la base par `rb`.
/// Rend `V_be`, `V_bc` et les courants de base et de collecteur ; `pnp` renverse tout.
fn common_emitter(supply: f64, rc: f64, drive: f64, rb: f64, pnp: bool) -> [f64; 4] {
    let whole = silicon(1e-3, 300.0, 0.0);
    let junction = Junction {
        saturation: whole.saturation / GAIN,
        ..whole
    };
    let sign = if pnp { -1.0 } else { 1.0 };
    // Nœuds : masse (émetteur), base, collecteur.
    let mut branches = [
        Branch {
            ends: [0, 1],
            resistance: rb,
            emf: sign * drive,
        },
        Branch {
            ends: [0, 2],
            resistance: rc,
            emf: sign * supply,
        },
        Branch {
            ends: [1, 0],
            resistance: 1.0,
            emf: 0.0,
        },
        Branch {
            ends: [1, 2],
            resistance: 1.0,
            emf: 0.0,
        },
    ];
    let diode = |branch| Diode {
        branch,
        reversed: pnp,
        junction,
        volts: 0.0,
    };
    let mut diodes = [diode(2), diode(3)];
    let mut transistors = [Transistor {
        forward: 0,
        backward: 1,
        ends: if pnp { [0, 2] } else { [2, 0] },
        saturation: whole.saturation,
        current: 0.0,
    }];
    let flow = solve_junctions(
        3,
        &mut branches,
        &[0.0; 3],
        &mut diodes,
        &mut transistors,
        &mut [],
    )
    .unwrap();
    [
        diodes[0].volts,
        diodes[1].volts,
        sign * flow.currents[0],
        sign * flow.currents[1],
    ]
}

/// Le même montage, résolu par deux dichotomies emboîtées sur les équations d'Ebers et Moll.
fn ebers_moll(supply: f64, rc: f64, drive: f64, rb: f64) -> [f64; 4] {
    let j = silicon(1e-3, 300.0, 0.0);
    let grown = |v: f64| (v / j.slope).exp() - 1.0;
    let currents = |vbe: f64, vbc: f64| {
        let base = j.saturation / GAIN * (grown(vbe) + grown(vbc));
        let across = j.saturation * (grown(vbe) - grown(vbc));
        [base, across - j.saturation / GAIN * grown(vbc)]
    };
    let root = |f: &dyn Fn(f64) -> f64| {
        let (mut low, mut high) = (-60.0, 1.2);
        for _ in 0..200 {
            let v = 0.5 * (low + high);
            if f(v) > 0.0 {
                high = v;
            } else {
                low = v;
            }
        }
        0.5 * (low + high)
    };
    // À `V_be` donné, le collecteur fixe `V_bc` : `V_ce = V_be − V_bc = E − R I_c`.
    let collector = |vbe: f64| root(&|vbc| vbc - vbe + supply - rc * currents(vbe, vbc)[1]);
    let vbe = root(&|vbe| vbe - drive + rb * currents(vbe, collector(vbe))[0]);
    let vbc = collector(vbe);
    let [base, collect] = currents(vbe, vbc);
    [vbe, vbc, base, collect]
}

#[test]
fn a_transistor_follows_ebers_and_moll() {
    // Actif, saturé, bloqué.
    for (supply, rc, drive, rb) in [
        (12.0, 1.0, 12.0, 1000.0),
        (12.0, 10.0, 12.0, 100.0),
        (12.0, 10.0, 0.0, 100.0),
    ] {
        let expected = ebers_moll(supply, rc, drive, rb);
        for pnp in [false, true] {
            let found = common_emitter(supply, rc, drive, rb, pnp);
            for (x, y) in found.iter().zip(expected).take(2) {
                assert!((x - y).abs() < 1e-5, "{found:?} au lieu de {expected:?}");
            }
            for (x, y) in found.iter().zip(expected).skip(2) {
                assert!(
                    (x - y).abs() <= 1e-4 * y.abs() + 1e-7,
                    "{found:?} au lieu de {expected:?}"
                );
            }
        }
    }
    // Actif : le collecteur prend cent fois le courant de la base ; saturé, `V_ce` est faible.
    let [_, _, base, collect] = common_emitter(12.0, 1.0, 12.0, 1000.0, false);
    assert!((collect / base - GAIN).abs() < 1e-3, "{}", collect / base);
    let [vbe, vbc, ..] = common_emitter(12.0, 10.0, 12.0, 100.0, false);
    assert!(vbe - vbc < 0.3, "{}", vbe - vbc);
}

#[test]
fn two_transistors_multiply_their_gains() {
    // Montage de Darlington : l'émetteur du premier est la base du second.
    let whole = silicon(1e-3, 300.0, 0.0);
    let junction = Junction {
        saturation: whole.saturation / GAIN,
        ..whole
    };
    // Nœuds : masse, première base, seconde base, collecteur commun.
    let mut branches = [
        Branch {
            ends: [0, 1],
            resistance: 1e6,
            emf: 12.0,
        },
        Branch {
            ends: [0, 3],
            resistance: 1.0,
            emf: 12.0,
        },
        Branch {
            ends: [1, 2],
            resistance: 1.0,
            emf: 0.0,
        },
        Branch {
            ends: [1, 3],
            resistance: 1.0,
            emf: 0.0,
        },
        Branch {
            ends: [2, 0],
            resistance: 1.0,
            emf: 0.0,
        },
        Branch {
            ends: [2, 3],
            resistance: 1.0,
            emf: 0.0,
        },
    ];
    let diode = |branch| Diode {
        branch,
        reversed: false,
        junction,
        volts: 0.0,
    };
    let mut diodes = [diode(2), diode(3), diode(4), diode(5)];
    let transistor = |forward, backward, ends| Transistor {
        forward,
        backward,
        ends,
        saturation: whole.saturation,
        current: 0.0,
    };
    let mut transistors = [transistor(0, 1, [3, 2]), transistor(2, 3, [3, 0])];
    let flow = solve_junctions(
        4,
        &mut branches,
        &[0.0; 4],
        &mut diodes,
        &mut transistors,
        &mut [],
    )
    .unwrap();
    let (base, collect) = (flow.currents[0], flow.currents[1]);
    // β₁ β₂ + β₁ + β₂ ; la fuite d'une jonction bloquée, amplifiée, ajoute 0,1 %.
    assert!(
        (collect / base - 10_200.0).abs() < 15.0,
        "{}",
        collect / base
    );
}

#[test]
fn a_thinner_base_and_a_heavy_emitter_raise_the_gain() {
    assert_eq!(gain("SILICIUM N", 0.01), 100.0);
    assert_eq!(gain("SILICIUM N+", 0.01), 300.0);
    assert!((gain("SILICIUM P", 0.005) - 200.0).abs() < 1e-9);
}

/// Source de 12 V, résistance `r` et canal, la grille à `gate` volts ; `p` renverse tout, et
/// `swapped` échange les deux bouts. Rend le courant de la boucle et la tension du canal.
fn channel_loop(gate: f64, r: f64, p: bool, swapped: bool) -> (f64, f64) {
    let sign = if p { -1.0 } else { 1.0 };
    // Nœuds : masse, haut du canal, grille. La grille ne tient que par sa source de tension.
    let mut branches = [
        Branch {
            ends: [0, 1],
            resistance: r,
            emf: sign * 12.0,
        },
        Branch {
            ends: [0, 2],
            resistance: 1.0,
            emf: sign * gate,
        },
        Branch {
            ends: [1, 0],
            resistance: 1e12,
            emf: 0.0,
        },
    ];
    let mut channels = [Channel {
        gate: 2,
        ends: if swapped { [0, 1] } else { [1, 0] },
        strength: 0.3,
        threshold: 2.0,
        p,
        volts: [0.0; 2],
        current: 0.0,
    }];
    let flow = solve_junctions(3, &mut branches, &[0.0; 3], &mut [], &mut [], &mut channels);
    let flow = flow.unwrap();
    (
        sign * flow.currents[0],
        sign * (flow.potentials[1] - flow.potentials[0]),
    )
}

#[test]
fn a_field_effect_channel_follows_the_square_law() {
    for (gate, r) in [(0.0, 1.0), (1.9, 1.0), (4.0, 1.0), (10.0, 1.0), (6.0, 10.0)] {
        // Solution exacte : `(E − V) / R = I(V)`, linéaire puis saturé.
        let (k, over) = (0.3, (gate - 2.0_f64).max(0.0));
        let saturated = 0.5 * k * over * over;
        let expected = if 12.0 - r * saturated >= over {
            saturated
        } else {
            // `R k V² / 2 − (R k V_ov + 1) V + E = 0`.
            let (a, b) = (0.5 * r * k, r * k * over + 1.0);
            let v = (b - (b * b - 48.0 * a).sqrt()) / (2.0 * a);
            (12.0 - v) / r
        };
        for p in [false, true] {
            for swapped in [false, true] {
                let (current, volts) = channel_loop(gate, r, p, swapped);
                assert!(
                    (current - expected).abs() < 1e-5,
                    "grille {gate} V : {current} au lieu de {expected}"
                );
                assert!((volts - (12.0 - r * expected)).abs() < 1e-4, "{volts}");
            }
        }
    }
}

/// Plus la bande est large, moins le soleil donne de courant mais plus la tension est haute.
/// La lumière d'une DEL ne produit que si ses photons sont assez énergiques.
#[test]
fn each_crystal_harvests_the_sun_and_only_strong_enough_lamp_light() {
    let [silicon, red, blue] =
        ["SILICIUM P", "ALINGAP P", "INGAN P"].map(|name| Semiconductor::doped(name).unwrap().0);
    let cells = [silicon, red, blue].map(|c| c.junction(&c, 0.01, 300.0, 1.0));
    // 40, 13 et 1,4 mA/cm² sur 100 cm².
    for (cell, amps) in cells.iter().zip([4.0, 1.30, 0.136]) {
        assert!((cell.photo - amps).abs() < 0.01, "{}", cell.photo);
    }
    let open = cells.map(|c| c.slope * (c.photo / c.saturation).ln_1p());
    assert!(open[0] < open[1] && open[1] < open[2], "{open:?}");
    // 100 W/m² de lumière rouge (1,9 eV) sur le silicium : `0,913 × 100 / 1,9`.
    let got = silicon.harvest(&silicon, 100.0, &red);
    assert!((got - 48.05).abs() < 0.1, "{got}");
    assert_eq!(blue.harvest(&blue, 100.0, &red), 0.0);
    assert!(red.harvest(&red, 100.0, &blue) > 0.0);
}

/// Un corps chaud ne donne que les photons au-dessus de la bande : comparé à la loi de Planck
/// intégrée pas à pas.
#[test]
fn a_hot_body_only_gives_the_photons_above_the_gap() {
    let silicon = Semiconductor::doped("SILICIUM P").unwrap().0;
    let blue = Semiconductor::doped("INGAN P").unwrap().0;
    for t in [1000.0_f64, 1400.0, 3000.0, 5772.0] {
        let [h, c, k, q] = [6.626_070e-34, 2.997_925e8, 1.380_649e-23, 1.602_177e-19_f64];
        // Photons de plus de 1,12 eV émis par m², par tranches d'un millième d'eV.
        let photons: f64 = (0..40_000)
            .map(|i| (1.12 + (f64::from(i) + 0.5) * 1e-3) * q)
            .map(|e| {
                2.0 * std::f64::consts::PI * e * e
                    / (h.powi(3) * c * c)
                    / ((e / (k * t)).exp() - 1.0)
                    * 1e-3
                    * q
            })
            .sum();
        let radiated = 5.670_374e-8 * t.powi(4);
        let expected = 0.913 * q * photons / radiated * 1000.0;
        let got = silicon.glow(&silicon, 1000.0, t);
        assert!(
            (got / expected - 1.0).abs() < 2e-3,
            "{t} K : {got}, {expected}"
        );
    }
    // Un fer rouge ne fait presque rien au silicium, rien du tout au cristal bleu.
    assert!(silicon.glow(&silicon, 1000.0, 900.0) < 0.5);
    assert!(blue.glow(&blue, 1000.0, 1400.0) < 1e-4);
}
