//! Chemin complet : exécution du binaire puis relecture du CSV exporté.

use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};

fn cli(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_simulation-cli"))
        .args(args)
        .output()
        .expect("lancement du CLI")
}

fn temp_file(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name)
}

#[test]
fn projectile_export() {
    let path = temp_file("projectile.csv");
    let output = cli(&[
        "projectile",
        "--integrator",
        "semi-implicit",
        "--out",
        path.to_str().unwrap(),
    ]);
    assert!(output.status.success(), "{output:?}");

    let csv = fs::read_to_string(&path).unwrap();
    let mut lines = csv.lines();
    assert_eq!(
        lines.next().unwrap(),
        "step,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s"
    );
    let rows: Vec<Vec<f64>> = lines
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 101);

    for (index, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), 8);
        assert_eq!(row[0], index as f64);
        assert!((row[1] - index as f64 * 0.01).abs() <= 1e-12);
    }
    assert_eq!(rows[0][2..], [1.0, 2.0, 10.0, 4.0, -3.0, 5.0]);

    let expected = [5.0, -1.0, 10.04595, 4.0, -3.0, -4.81];
    for (actual, expected) in rows[100][2..].iter().zip(expected) {
        assert!((actual - expected).abs() <= 1e-10, "{actual} ≠ {expected}");
    }
}

#[test]
fn standard_output_with_options() {
    let output = cli(&["free-fall", "--dt", "0.5", "--steps", "2", "--mass", "3"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    assert_eq!(text.lines().count(), 4);
}

#[test]
fn invalid_input_fails_without_touching_the_output_file() {
    let path = temp_file("preserved.csv");
    fs::write(&path, "à conserver").unwrap();
    let out = path.to_str().unwrap();

    for args in [
        ["free-fall", "--dt", "0", "--out", out],
        ["free-fall", "--dt", "NaN", "--out", out],
        ["free-fall", "--mass", "-1", "--out", out],
        ["free-fall", "--steps", "-3", "--out", out],
    ] {
        let output = cli(&args);
        assert!(!output.status.success(), "{args:?}");
        assert!(!output.stderr.is_empty(), "{args:?}");
    }
    assert_eq!(fs::read_to_string(&path).unwrap(), "à conserver");
}

#[test]
fn usage_errors_and_help() {
    assert_eq!(cli(&[]).status.code(), Some(2));
    assert_eq!(cli(&["inconnu"]).status.code(), Some(2));
    assert_eq!(cli(&["free-fall", "--dt"]).status.code(), Some(2));
    assert_eq!(cli(&["free-fall", "--x", "1"]).status.code(), Some(2));
    assert!(cli(&["--help"]).status.success());
}

#[test]
fn oscillator_scenario() {
    let output = cli(&[
        "oscillator",
        "--steps",
        "25",
        "--integrator",
        "semi-implicit",
    ]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let last: Vec<f64> = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .map(|value| value.parse().unwrap())
        .collect();
    // Quart de période : valeurs d'Euler semi-implicite à h = 0.01 s.
    assert!(
        (last[2] + 0.031689940570227).abs() <= 1e-10,
        "x = {}",
        last[2]
    );
    assert!(
        (last[5] + 6.286288021851852).abs() <= 1e-10,
        "v = {}",
        last[5]
    );
}

#[test]
fn drag_scenario() {
    let output = cli(&["quadratic-drag", "--integrator", "semi-implicit"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    assert_eq!(text.lines().count(), 202);
    let z: f64 = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .nth(4)
        .unwrap()
        .parse()
        .unwrap();
    // Altitude à T = 2 s : solution exacte plus écart attendu à h = 0.01 s.
    assert!((z - 16.86248384471859).abs() <= 1e-9, "z = {z}");
}

#[test]
fn sphere_drag_scenario() {
    let output = cli(&["sphere-drag", "--integrator", "semi-implicit"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let z: f64 = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .nth(4)
        .unwrap()
        .parse()
        .unwrap();
    assert!((z - 17.545459572964255).abs() <= 1e-9, "z = {z}");
}

#[test]
fn water_sink_scenario() {
    let output = cli(&["water-sink", "--integrator", "semi-implicit"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let z: f64 = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .nth(4)
        .unwrap()
        .parse()
        .unwrap();
    assert!((z + 0.6739980294517574).abs() <= 1e-9, "z = {z}");
}

#[test]
fn float_scenario() {
    let output = cli(&["float", "--integrator", "semi-implicit"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let z: f64 = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .nth(4)
        .unwrap()
        .parse()
        .unwrap();
    assert!((z + 0.008968709379012728).abs() <= 1e-9, "z = {z}");
}

#[test]
fn integrator_option() {
    // Chute libre à T = 2 s : écart de +0.0981, -0.0981 et 0 m selon la méthode.
    for (name, expected_z) in [
        ("euler", 10.4781),
        ("semi-implicit", 10.2819),
        ("verlet", 10.38),
    ] {
        let output = cli(&["free-fall", "--integrator", name]);
        assert!(output.status.success(), "{output:?}");
        let text = String::from_utf8(output.stdout).unwrap();
        let z: f64 = text
            .lines()
            .last()
            .unwrap()
            .split(',')
            .nth(4)
            .unwrap()
            .parse()
            .unwrap();
        assert!((z - expected_z).abs() <= 1e-10, "{name} : z = {z}");
    }
    assert_eq!(
        cli(&["free-fall", "--integrator", "rk4"]).status.code(),
        Some(2)
    );
}

#[test]
fn several_bodies_export() {
    let output = cli(&["drop-race", "--integrator", "semi-implicit"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let mut lines = text.lines();
    assert_eq!(
        lines.next().unwrap(),
        "step,body,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s"
    );
    let rows: Vec<Vec<f64>> = lines
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 201 * 3);

    // Altitudes à T = 2 s, identiques à celles des scénarios à un corps.
    let expected = [10.2819, 16.86248384471859, 17.545459572964255];
    for (row, (body, z)) in rows[rows.len() - 3..].iter().zip((0..).zip(expected)) {
        assert_eq!(row[0], 200.0);
        assert_eq!(row[1], f64::from(body));
        assert!((row[5] - z).abs() <= 1e-9, "corps {body} : z = {}", row[5]);
    }
    assert_eq!(cli(&["drop-race", "--mass", "2"]).status.code(), Some(2));
}

#[test]
fn bounce_scenario() {
    let output = cli(&["bounce"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let heights: Vec<f64> = text
        .lines()
        .skip(1)
        .map(|line| line.split(',').nth(4).unwrap().parse().unwrap())
        .collect();
    assert_eq!(heights.len(), 2001);
    // La balle de rayon 0.1 m ne traverse jamais le sol.
    assert!(heights.iter().all(|&z| z >= 0.1 - 1e-12));
}

#[test]
fn stack_export_ends_as_a_column() {
    let output = cli(&["stack"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let last: Vec<Vec<f64>> = text
        .lines()
        .rev()
        .take(3)
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    // Colonnes step, body, time, x, y, z : cubes de 20 cm posés sans écart.
    for (row, height) in last.iter().zip([0.5, 0.3, 0.1]) {
        assert!((row[5] - height).abs() <= 1e-6, "{row:?}");
    }
}

#[test]
fn tumble_export_has_rotation_columns() {
    let output = cli(&["tumble"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(
        text.lines()
            .next()
            .unwrap()
            .ends_with("wy_rad_per_s,wz_rad_per_s")
    );
    let last: Vec<f64> = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    assert_eq!(last.len(), 15);
    // Quaternion unitaire ; le pavé est posé et immobile.
    let norm: f64 = last[8..12].iter().map(|q| q * q).sum();
    assert!((norm - 1.0).abs() <= 1e-12);
    assert!(last[12..].iter().all(|w| w.abs() <= 1e-3), "{last:?}");
}

#[test]
fn verlet_is_the_default_and_exact_for_a_projectile() {
    let output = cli(&["projectile"]);
    assert!(output.status.success(), "{output:?}");
    let text = String::from_utf8(output.stdout).unwrap();
    let last: Vec<f64> = text
        .lines()
        .last()
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    // r₀ + v₀ t + ½ g t² à t = 1 s, sous accélération constante.
    for (actual, expected) in last[2..].iter().zip([5.0, -1.0, 10.095, 4.0, -3.0, -4.81]) {
        assert!((actual - expected).abs() <= 1e-10, "{actual} ≠ {expected}");
    }
}
