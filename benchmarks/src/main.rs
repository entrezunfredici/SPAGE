//! Mesures de performance reproductibles.
//!
//! ```sh
//! cargo run --release -p benchmarks                      # tout, tous les cœurs
//! cargo run --release -p benchmarks -- tas-60 --fils 1 --repetitions 3
//! ```
//!
//! Chaque ligne donne les temps par pas, puis de quoi juger que la physique n'a
//! pas changé : empreinte des bits, pas non convergés, énergie, recouvrement et
//! dérive. Une optimisation sans effet sur le résultat garde l'empreinte.

mod scenes;
mod stats;

use std::process::ExitCode;
use std::time::Instant;

use engine_core::Compute;
use scenes::{Outcome, SCENARIOS, Scene};
use stats::Stats;

struct Options {
    names: Vec<String>,
    compute: Compute,
    repetitions: usize,
}

fn options(mut arguments: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut options = Options {
        names: Vec::new(),
        compute: Compute::new(),
        repetitions: 1,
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
fn measure(name: &str, steps: usize, compute: &Compute) -> Result<Outcome, String> {
    let mut scene = Scene::build(name, compute).ok_or("scénario inconnu")?;
    let mut times = Vec::with_capacity(steps);
    for step in 0..steps {
        let start = Instant::now();
        scene
            .advance()
            .map_err(|error| format!("{name}, pas {step} : {error}"))?;
        times.push(start.elapsed().as_secs_f64() * 1e3);
    }
    let time = Stats::of(&times).ok_or("aucun pas mesuré")?;
    let outcome = scene.outcome();
    let shown = |value: Option<f64>| value.map_or("–".to_string(), |v| format!("{v:.2e}"));
    println!(
        "| {name} | {steps} | {:.3} | {:.3} | {:.3} | {:.3} | {:.3} | {} | {} | {} | {} | `{:016x}` |",
        time.mean,
        time.median,
        time.p95,
        time.p99,
        time.worst,
        outcome.unconverged,
        shown(outcome.energy),
        shown(outcome.overlap),
        shown(outcome.drift),
        outcome.fingerprint,
    );
    Ok(outcome)
}

fn run() -> Result<(), String> {
    let options = options(std::env::args().skip(1))?;
    println!(
        "Fils : {}. Temps en ms par pas.\n",
        options.compute.threads()
    );
    println!(
        "| Scénario | Pas | Moyenne | Médiane | p95 | p99 | Pire | Non convergés | ΔE (J) | Recouvrement (m) | Dérive (m) | Empreinte |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|");
    for (name, _, steps) in SCENARIOS {
        if !options.names.iter().any(|wanted| wanted == name) {
            continue;
        }
        let first = measure(name, steps, &options.compute)?;
        for _ in 1..options.repetitions {
            if measure(name, steps, &options.compute)? != first {
                return Err(format!(
                    "{name} : résultat différent d'une répétition à l'autre"
                ));
            }
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            eprintln!("\nusage : benchmarks [scénario…] [--fils N] [--repetitions N]");
            for (name, what, steps) in SCENARIOS {
                eprintln!("  {name:<14} {what} ({steps} pas)");
            }
            ExitCode::FAILURE
        }
    }
}
