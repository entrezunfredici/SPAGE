//! Mesures de performance reproductibles.
//!
//! ```sh
//! cargo run --release -p benchmarks                      # tout, tous les cœurs
//! cargo run --release -p benchmarks -- tas-60 --fils 1 --repetitions 3
//! cargo run --release -p benchmarks -- tas-60 --graine 3 --json mesures.json
//! ```
//!
//! Chaque ligne donne les temps par pas, puis de quoi juger que la physique n'a
//! pas changé : empreinte des bits, pas non convergés, énergie, recouvrement et
//! dérive. Une optimisation sans effet sur le résultat garde l'empreinte. Le
//! recouvrement maximal et la plus grande hausse d'énergie en un pas sont relevés
//! après chaque pas, hors chronométrage. `--json` écrit aussi les résultats, avec
//! le commit, pour garder l'historique des mesures.

mod scenes;
mod stats;

use std::fmt::Write as _;
use std::process::{Command, ExitCode};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use engine_core::Compute;
use scenes::{Outcome, SCENARIOS, SEED, Scene};
use stats::Stats;

struct Options {
    names: Vec<String>,
    compute: Compute,
    repetitions: usize,
    seed: u64,
    json: Option<String>,
}

/// Une ligne mesurée, pour l'export.
struct Measured {
    name: String,
    steps: usize,
    time: Stats,
    outcome: Outcome,
}

fn options(mut arguments: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut options = Options {
        names: Vec::new(),
        compute: Compute::new(),
        repetitions: 1,
        seed: SEED,
        json: None,
    };
    while let Some(argument) = arguments.next() {
        let mut number = || {
            arguments
                .next()
                .and_then(|value| value.parse::<usize>().ok())
                .filter(|&value| value > 0)
                .ok_or(format!("{argument} attend un entier positif"))
        };
        match argument.as_str() {
            "--fils" => options.compute = Compute::with_threads(number()?)?,
            "--repetitions" => options.repetitions = number()?,
            "--graine" => options.seed = number()? as u64,
            "--json" => {
                options.json = Some(arguments.next().ok_or("--json attend un fichier")?);
            }
            name if SCENARIOS.iter().any(|s| s.0 == name) => options.names.push(argument),
            other => return Err(format!("scénario ou option inconnu : {other}")),
        }
    }
    if options.names.is_empty() {
        options.names = SCENARIOS.iter().map(|s| s.0.to_string()).collect();
    }
    Ok(options)
}

/// Mesure un scénario et écrit sa ligne.
fn measure(name: &str, steps: usize, options: &Options) -> Result<Measured, String> {
    let mut scene =
        Scene::build_seeded(name, &options.compute, options.seed).ok_or("scénario inconnu")?;
    let mut times = Vec::with_capacity(steps);
    for step in 0..steps {
        let start = Instant::now();
        scene
            .advance()
            .map_err(|error| format!("{name}, pas {step} : {error}"))?;
        times.push(start.elapsed().as_secs_f64() * 1e3);
        scene.observe();
    }
    let time = Stats::of(&times).ok_or("aucun pas mesuré")?;
    let outcome = scene.outcome();
    let shown = |value: Option<f64>| value.map_or("–".to_string(), |v| format!("{v:.2e}"));
    println!(
        "| {name} | {steps} | {:.3} | {:.3} | {:.3} | {:.3} | {:.3} | {} | {} | {} | {} | {} | {} | `{:016x}` |",
        time.mean,
        time.median,
        time.p95,
        time.p99,
        time.worst,
        outcome.unconverged,
        shown(outcome.energy),
        shown(outcome.worst_gain),
        shown(outcome.overlap),
        shown(outcome.worst_overlap),
        shown(outcome.drift),
        outcome.fingerprint,
    );
    Ok(Measured {
        name: name.to_string(),
        steps,
        time,
        outcome,
    })
}

/// Sortie d'une commande git, sans retour à la ligne ; `None` hors d'un dépôt.
fn git(arguments: &[&str]) -> Option<String> {
    let output = Command::new("git").args(arguments).output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
}

/// Nombre JSON, ou `null` pour une valeur absente ou non finie.
fn number(value: Option<f64>) -> String {
    value
        .filter(|v| v.is_finite())
        .map_or("null".to_string(), |v| format!("{v:e}"))
}

/// Résultats au format JSON (écrit à la main : pas de dépendance pour si peu).
fn json(options: &Options, measured: &[Measured]) -> String {
    let commit = git(&["rev-parse", "HEAD"]).map_or("null".to_string(), |c| format!("\"{c}\""));
    let dirty = git(&["status", "--porcelain"]).is_some_and(|status| !status.is_empty());
    let seconds = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let mut out = String::new();
    let _ = write!(
        out,
        "{{\n  \"commit\": {commit},\n  \"dirty\": {dirty},\n  \"unix_time\": {seconds},\n  \"threads\": {},\n  \"seed\": {},\n  \"scenarios\": [",
        options.compute.threads(),
        options.seed
    );
    for (rank, m) in measured.iter().enumerate() {
        let o = &m.outcome;
        let _ = write!(
            out,
            "{}\n    {{\"name\": \"{}\", \"steps\": {}, \"mean_ms\": {}, \"median_ms\": {}, \"p95_ms\": {}, \"p99_ms\": {}, \"worst_ms\": {}, \"unconverged\": {}, \"energy_j\": {}, \"worst_gain_j\": {}, \"overlap_m\": {}, \"worst_overlap_m\": {}, \"drift_m\": {}, \"fingerprint\": \"{:016x}\"}}",
            if rank == 0 { "" } else { "," },
            m.name,
            m.steps,
            number(Some(m.time.mean)),
            number(Some(m.time.median)),
            number(Some(m.time.p95)),
            number(Some(m.time.p99)),
            number(Some(m.time.worst)),
            o.unconverged,
            number(o.energy),
            number(o.worst_gain),
            number(o.overlap),
            number(o.worst_overlap),
            number(o.drift),
            o.fingerprint,
        );
    }
    out.push_str("\n  ]\n}\n");
    out
}

fn run() -> Result<(), String> {
    let options = options(std::env::args().skip(1))?;
    println!(
        "Fils : {}. Temps en ms par pas.\n",
        options.compute.threads()
    );
    println!(
        "| Scénario | Pas | Moyenne | Médiane | p95 | p99 | Pire | Non convergés | ΔE (J) | Hausse max par pas (J) | Recouvrement (m) | Recouvrement max (m) | Dérive (m) | Empreinte |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    let mut measured = Vec::new();
    for (name, _, steps) in SCENARIOS {
        if !options.names.iter().any(|wanted| wanted == name) {
            continue;
        }
        let first = measure(name, steps, &options)?;
        for _ in 1..options.repetitions {
            if measure(name, steps, &options)?.outcome != first.outcome {
                return Err(format!(
                    "{name} : résultat différent d'une répétition à l'autre"
                ));
            }
        }
        measured.push(first);
    }
    if let Some(path) = &options.json {
        std::fs::write(path, json(&options, &measured))
            .map_err(|error| format!("{path} : {error}"))?;
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            eprintln!(
                "\nusage : benchmarks [scénario…] [--fils N] [--repetitions N] [--graine N] [--json FICHIER]"
            );
            for (name, what, steps) in SCENARIOS {
                eprintln!("  {name:<14} {what} ({steps} pas)");
            }
            ExitCode::FAILURE
        }
    }
}
